"""4.33 — khung lệnh KEYA so với các ví dụ in trong tài liệu KYDAS-S2A V2.3 (trang 36-46)."""
import importlib.util, os, sys
P = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "hiep_robot2", "keya_protocol.py")
spec = importlib.util.spec_from_file_location("keya_protocol_433", P); K = importlib.util.module_from_spec(spec)
sys.modules["keya_protocol_433"] = K; spec.loader.exec_module(K)
H = bytes.fromhex


def test_rs485_control_frames():
    c = K.Codec("rs485", 1)
    assert c.speed(0, 0, 1) == H("E0 01 01 00 00 00 00 00 00 00 00 E2")
    assert c.speed(0, 0, 3) == H("E0 01 03 00 00 00 00 00 00 00 00 E4")
    assert c.speed(1000, 0, 1) == H("E0 01 01 00 00 03 E8 00 00 00 00 CD")
    assert c.speed(1000, 1000, 3) == H("E0 01 03 00 00 03 E8 00 00 03 E8 BA")
    assert c.speed(-1000, -1000, 3) == H("E0 01 03 FF FF FC 18 FF FF FC 18 08")
    assert c.speed(10000, 10000, 3) == H("E0 01 03 00 00 27 10 00 00 27 10 52")
    assert c.disable() == H("E0 01 00 00 00 00 00 00 00 00 00 E1")
    assert c.query(K.QUERY_SPEED) == H("ED 01 02 00 00 00 00 00 00 00 00 F0")
    assert c.query(K.QUERY_ENCODER) == H("ED 01 08 00 00 00 00 00 00 00 00 F6")


def test_rs232_frames_unchanged():
    c = K.Codec("rs232")
    assert c.speed(1000, 0, 1) == H("E0 01 00 00 00 00 03 E8 00 00 00 00")
    assert c.query(K.QUERY_FAULT) == H("ED 07") + bytes(10)


def test_replies():
    c = K.Codec("rs485", 1)
    r, = c.feed(H("ED 01 02 01 F5 FE 0E 00 00 00 00 F2")); assert K.decode_pair(r) == (501, -498)
    b = H("ED 01 08 00 00 27 10 FF FE 79 60"); r, = c.feed(b + bytes((sum(b) & 255,))); assert K.decode_encoder(r) == (10000, -100000)
    b = H("ED 01 06 00 22 FF E4 FF E5 00 00"); r, = c.feed(b + bytes((sum(b) & 255,))); assert K.decode_temperature(r, True) == (34, None, None)
    d = K.Codec("rs232")
    r, = d.feed(H("ED 03 00 01 00 04 00 00 00 00 00 00")); assert K.decode_pair(r) == (1, 4)      # 1 A và 4 A
    r, = d.feed(H("ED 07 08 01 00 01 00 00 00 00 00 00")); f = K.decode_fault(r)
    assert K.fault_text(f[0]) == "Hall / encoder" and K.real_faults(f[1]) == 0      # motor 2 chỉ đang tắt: không phải lỗi


def test_stream_noise_split_and_echo():
    c = K.Codec("rs485", 1); good = H("ED 01 02 01 F5 FE 0E 00 00 00 00 F2")
    out = c.feed(b"\x00\xED\x01" + good[:5]) + c.feed(good[5:]); assert [K.decode_pair(r) for r in out] == [(501, -498)]
    bad = bytearray(good); bad[4] ^= 0x10; assert c.feed(bytes(bad) + good)[-1].data[:2] == H("01 F5")
    assert not c.echo_seen and c.feed(c.speed(5, 5, 3)) == [] and c.echo_seen
    assert K.Codec("rs485", 2).feed(good) == []                                     # của driver khác trên cùng dây


def test_top_speed():
    assert abs(K.max_wheel_speed_mps(1500, 10, 0.10) - 1.571) < 0.001
