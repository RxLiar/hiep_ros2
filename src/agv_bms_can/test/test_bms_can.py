import struct
from agv_bms_can.bms_can_protocol import BmsCanDecoder


def test_daly_can_decode():
    dec = BmsCanDecoder("daly_can")
    # 25.8V (258), 0, -5.0A (30000-50=29950), 85.5% (855)
    frame = struct.pack(">HHHH", 258, 258, 29950, 855)
    assert dec.decode(0x18904001, frame) is True
    assert dec.reading.voltage_v == 25.8
    assert dec.reading.current_a == -5.0
    assert dec.reading.soc_pct == 85.5
    assert dec.reading.charging is False


def test_generic_can_decode():
    dec = BmsCanDecoder("generic_can")
    frame = struct.pack("<HhHH", 2640, 1250, 912, 0)
    assert dec.decode(0x100, frame) is True
    assert dec.reading.voltage_v == 26.4
    assert dec.reading.current_a == 12.5
    assert dec.reading.soc_pct == 91.2
    assert dec.reading.charging is True
