"""4.28.3 — hàng đợi lệnh PLC: lệnh dừng không mất, lệnh cũ không chạy muộn, số thứ tự không bị STALE."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from hiep_robot2.plc_cmd_queue import PendingCommand as C, PlcCommandQueue, advance_sequence, initial_sequence


class Clk:
    t = 100.0
    def __call__(self): return self.t


def q(**k):
    clk, drops = Clk(), []
    return PlcCommandQueue(clock=clk, on_drop=lambda i, w: drops.append((i.description, w)), **k), clk, drops


def cv(n, stop=False, d=None):
    return C(1, "CV", b"", d or f"cv{n}{'-stop' if stop else ''}", stop, f"CV{n}")


STOPALL = lambda: C(1, "STOPALL", b"", "stopall", True, "ALL")


def names(queue):
    out = []
    while (c := queue.pop()) is not None:
        out.append(c.description)
    return out


def test_stop_survives_full_queue():
    qq, _, drops = q(max_normal=32)
    qq.push(cv(1, stop=True)); qq.push(STOPALL())
    for i in range(100):
        qq.push(C(1, "AUX", b"", f"aux{i}", target="AUX"))
    assert len(drops) == 68 and all(w == "hàng đợi đầy" for _, w in drops)
    assert names(qq)[0] == "stopall"


def test_stop_cancels_older_run_of_same_belt_only():
    qq, _, drops = q()
    qq.push(cv(1)); qq.push(cv(2)); qq.push(cv(1, stop=True))
    assert names(qq) == ["cv1-stop", "cv2"] and [d for d, _ in drops] == ["cv1"]


def test_run_after_stop_is_kept_in_order():
    qq, _, _ = q()
    qq.push(cv(1, stop=True)); qq.push(cv(1))
    assert names(qq) == ["cv1-stop", "cv1"]


def test_stopall_clears_everything_moving():
    qq, _, _ = q()
    qq.push(cv(1)); qq.push(C(1, "FORK", b"", "fork", target="FORK")); qq.push(cv(3, stop=True)); qq.push(STOPALL())
    assert names(qq) == ["stopall"]


def test_old_command_expires_but_stop_and_led_do_not():
    qq, clk, drops = q(max_age_s=1.0)
    qq.push(cv(1)); qq.push(cv(2, stop=True)); qq.push(C(1, "LED", b"", "led", target="LED"))
    clk.t += 1.1
    assert names(qq) == ["cv2-stop", "led"] and drops == [("cv1", "quá 1 s")]


def test_link_lost_and_offline_push():
    qq, _, _ = q()
    qq.push(cv(1)); qq.push(cv(2, stop=True))
    assert qq.link_lost() == 1
    assert qq.push(cv(3), connected=False) is False
    assert qq.push(STOPALL(), connected=False) is True
    for m in range(5):
        qq.push(C(1, "LED", b"", f"led{m}", target="LED"), connected=False)
    assert names(qq) == ["stopall", "led4"]                 # chỉ trạng thái đèn mới nhất


def test_restore_only_stop():
    qq, _, _ = q()
    qq.restore(cv(1)); assert len(qq) == 0
    qq.restore(cv(1, stop=True)); assert names(qq) == ["cv1-stop"]


def _newer(a, b):                                           # cách firmware so: int32(a - b) > 0
    return 0 < ((a - b) & 0xFFFFFFFF) < 0x80000000


def test_sequence_seed_newer_after_restart_and_wrap():
    t0 = 1797900000.0
    old = initial_sequence(t0)
    for _ in range(100 * 60):                               # chạy 60 s ở 100 lệnh/s
        old = advance_sequence(old)
    assert _newer(initial_sequence(t0 + 61), old)
    assert advance_sequence(0xFFFFFFFF) == 1 and _newer(1, 0xFFFFFFFF)
