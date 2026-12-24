"""5.2.2 — mất lidar (E001, E002) và chạm bumper (E021) chỉ khoá AUTO; dừng khẩn (E008) khoá hết."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import mock_ros as R
R.install()
from types import SimpleNamespace as N
from agv_control import mode_core as M, mode_manager_node as MN


def test_contact_and_lidar_errors_keep_manual():
    E = sys.modules["agv_interfaces.msg"].ErrorEvent; E.BLOCKS_AUTO, E.BLOCKS_MANUAL, E.CLASS_SAFETY = 1, 2, 9
    err = lambda c, cls=1, b=3: N(errors=[N(code=c, blocks=b, error_class=cls)])
    src = open(MN.__file__, encoding="utf-8").read(); assert '"manual_ok_codes", "E001,E002,E021"' in src
    R.Node.create_service = lambda *a, **k: None
    n = None
    for name in ("build_node_class", "_node_class", "make_node_class"):
        if hasattr(MN, name): n = getattr(MN, name)()()
    assert n is not None
    for c, cls in (("E001", 1), ("E002", 1), ("E021", 9)):
        n._on_errors(err(c, cls)); assert n.modes.request(M.MANUAL, "hmi:gamepad")[0] and n.modes.effective() == M.MANUAL
        n.modes.set_speed(0, 0); assert not n.modes.request(M.AUTO, "hmi")[0], c + " vẫn khoá AUTO"
    n._on_errors(err("E008", 9)); assert n.modes.effective() == M.ESTOP; n._on_errors(err("E005")); assert n.modes.effective() == M.FAULT, "lỗi motor vẫn khoá lái tay"
