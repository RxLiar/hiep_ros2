"""4.22 — khung thang máy phía robot: bảng bit PIO và máy trạng thái mất mạng trong cabin."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_executive.elevator import fallback as fb
from agv_executive.elevator.link import ElevatorStatus, PioElevatorLink, OpcUaElevatorLink


def test_pio_bits_roundtrip():
    sent = []
    inp = {"m": None}
    link = PioElevatorLink(sent.append, lambda: inp["m"])
    assert link.poll(0).online is False
    link.request_agv_mode(True)
    link.call_floor(3)
    link.hold_door(True)
    assert link.out_mask == 0b0010_0111 and sent[-1] == link.out_mask
    inp["m"] = 0b0010_0101          # chế độ robot, tầng 2, cửa mở
    st = link.poll(0)
    assert (st.online, st.agv_mode, st.floor, st.door_open, st.fault) == (True, True, 2, True, False)
    try:
        link.call_floor(16)
        assert False
    except ValueError:
        pass
    assert OpcUaElevatorLink("opc.tcp://x").poll(0).online is False


def _st(**k):
    return ElevatorStatus(online=True, **k)


def test_fallback_exit_when_target_floor_open():
    m = fb.CabinFallback(2, {"level": 1})
    assert m.tick(0, _st(floor=1), False) == []
    acts = m.tick(5, _st(floor=2, door_open=True), False)
    assert ("exit_to_door", {"level": 2}) in acts and m.state == fb.EXIT_OK
    assert ("exited", True) in m.exited() and m.state == fb.DONE


def test_fallback_timeout_returns_or_holds():
    m = fb.CabinFallback(3, {"level": 1, "map_id": "M1"})
    m.tick(0, _st(floor=2), False)
    acts = m.tick(121, _st(floor=2), False)
    assert ("call", 1) in acts and m.state == fb.RETURN_CALL
    acts = m.tick(130, _st(floor=1, door_open=True), False)
    assert any(a[0] == "switch_map" for a in acts) and m.state == fb.RETURN_EXIT
    m2 = fb.CabinFallback(3, {"level": 1})
    m2.tick(0, _st(floor=2), False)
    acts = m2.tick(121, _st(floor=2, fault=True), False)
    assert acts[0][1] == "E603" and m2.state == fb.HOLD_FAULT and m2.events
