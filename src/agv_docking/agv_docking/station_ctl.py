"""station_ctl.py (5.5.0) — chạy chương trình đường vào / đường ra của điểm nhận hàng. Thuần Python, node chỉ nạp cảm biến và gửi (v, w).

Trình tự VÀO:  từng đoạn của ``entry`` -> SETTLE (đứng yên, đo trung bình) -> đạt: DONE
    lệch góc            -> YAW_FIX  xoay tại chỗ thật chậm
    chỉ lệch dọc hướng xe -> NUDGE    nhích tới / lui vài mm tới vài cm
    lệch ngang          -> RETRY_OUT đi ngược lại một đoạn rồi bám mốc vào lại (tối đa tol.retries; 0 = không bao giờ đi ngược)
Vị trí xe trong khung trạm F = odom + phép sửa liên tục theo mốc. Chưa thấy mốc thì dùng vị trí trên bản đồ; vào đoạn bám mốc thì BẮT BUỘC thấy mốc.

Mã lỗi giữ như docking cũ: D01 giá chưa sẵn sàng, D02 không thấy mốc, D03 không đạt sai số, D04 vật cản, D05 quá giờ, D06 cài đặt sai.
"""
from __future__ import annotations

import math
from typing import Optional

from agv_docking import landmarks as LM
from agv_docking import station_geom as G
from agv_docking.dock_core import DONE, FAILED, IDLE, RETRY_OUT, SETTLE, WAIT_READY, YAW_FIX, Output

RUN, NUDGE, WAITING, SEEK = "RUN", "NUDGE", "WAITING", "SEEK"
CODE_TEXT = {"qr_no_camera": "chưa có camera đọc QR", "mirrors_few": "cần ít nhất 2 tấm phản quang", "mirrors_close": "hai tấm phản quang quá sát nhau",
             "stop_hits": "chỗ dừng chạm vào giá", "path_hits": "đường vào hoặc ra quẹt giá", "entry_track_last": "đoạn cuối đường vào phải là bám mốc",
             "exit_track": "đường ra không dùng bám mốc", "exit_empty": "chưa có đường ra", "seg_range": "số liệu một đoạn ngoài giới hạn"}


def _c(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class _Path:
    """Một đoạn đã rời rạc hoá; tìm vị trí gần nhất chỉ đi tới, không nhảy lui."""

    def __init__(self, seg: dict, start):
        self.seg, self.d = seg, G.direction(seg)
        self.pts = G.sample(seg, start)
        self.len = self.pts[-1][4]
        self.i = 0

    def project(self, p):
        best, bi = 9e9, self.i
        for k in range(self.i, min(len(self.pts), self.i + 40)):
            q = self.pts[k]
            e = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2
            if e < best:
                best, bi = e, k
        self.i = bi
        q = self.pts[bi]
        c, s = math.cos(q[2]), math.sin(q[2])
        dx, dy = p[0] - q[0], p[1] - q[1]
        ahead = (c * dx + s * dy) * self.d                   # phần lẻ giữa hai mẫu
        return -s * dx + c * dy, G.wrap(p[2] - q[2]), q[3], self.len - q[4] - ahead


class StationController:
    LOOK_M = 0.22            # sửa lệch ngang trong khoảng bấy nhiêu mét
    K_YAW = 2.2
    STOP_LEAD_S = 0.10       # bù trễ động cơ khi dừng
    LOST_M, LOST_S, SEEK_M, SEEK_V = 0.60, 12.0, 0.60, 0.05                  # mất mốc được đi tiếp bằng odom tối đa 0,6 m; lúc đỗ luôn phải đo lại đủ 2 gương

    def __init__(self, station: dict, half_len: float = 0.95, half_w: float = 0.40, timeout_s: float = 120.0, ready_timeout_s: float = 30.0,
                 obstacle_timeout_s: float = 20.0):
        self.st = G.normalize(station)
        self.half_len, self.half_w = half_len, half_w
        self.timeout_s, self.ready_timeout_s, self.obstacle_timeout_s = timeout_s, ready_timeout_s, obstacle_timeout_s
        self.state, self.error_code, self.detail, self.result = IDLE, "", "", {}
        self.mode, self.retries, self.fix = "", 0, None
        self.T = None                                        # F <- odom
        self.speed_cap = 0.0
        self.seg_no = 0

    # ------------------------------------------------------------------ bắt đầu
    def _begin(self, mode: str, now: float, odom, pose_f) -> bool:
        self.__init__(self.st, self.half_len, self.half_w, self.timeout_s, self.ready_timeout_s, self.obstacle_timeout_s)
        self.mode, self.t0, self.t_state = mode, now, now
        bad = [c for sec, lvl, c, _ in G.problems(self.st, self.half_len, self.half_w) if lvl == "error" and not (mode == "undock" and sec in ("entry", "mirrors", "qr"))]
        if bad:
            self._fail("D06", "; ".join(CODE_TEXT.get(c, c) for c in bad))
            return False
        self.T = G.compose(pose_f, G.inverse(odom))
        self.t_fix, self.d_fix, self.odom_fix, self.locked = now, 0.0, odom, 0
        self.last_seen = []
        self.d_all, self.any_fix, self.why = 0.0, False, "không có dữ liệu lidar"
        self.obst_since = None
        self._acc, self._nudges, self._yaws, self._yf = [], 0, 0, None
        self.win, self.ext = LM.Window(), LM.Extras()        # 5.5.1
        return True

    def start_dock(self, now, odom, pose_f=None) -> None:
        """pose_f: xe trong khung F theo bản đồ (None: coi như đứng đúng điểm chờ)."""
        want = G.entry_start(self.st)
        p = pose_f if pose_f is not None else want
        if not self._begin("dock", now, odom, p):
            return
        if math.hypot(p[0] - want[0], p[1] - want[1]) > 0.6 or abs(G.wrap(p[2] - want[2])) > math.radians(30):
            self._fail("D06", f"xe đứng cách điểm chờ {math.hypot(p[0] - want[0], p[1] - want[1]):.2f} m, góc lệch "
                              f"{math.degrees(abs(G.wrap(p[2] - want[2]))):.0f}°")
            return
        self.segs, self.base = list(self.st["entry"]), want
        self.state = WAIT_READY if self.st.get("require_ready") else RUN
        self._next(0, want)

    def start_undock(self, now, odom, pose_f=None) -> None:
        p = pose_f if pose_f is not None else G.stop_pose(self.st)
        if not self._begin("undock", now, odom, p):
            return
        at = G.leave_at(self.st, p)                          # 5.5.1: ra được từ bất kỳ chỗ nào trên đường vào hoặc đường ra
        if at is None:
            self._fail("D06", "xe lệch khỏi đường ra quá 25 cm hoặc 20°, cần lái tay ra")
            return
        self.segs, self.state = at[0], RUN
        self._next(at[1], at[2])
        self.path.i = at[3]

    def _next(self, k: int, start) -> None:
        self.k, self.start, self.path, self.seg_no = k, start, None, k + 1
        if k < len(self.segs):
            s = self.segs[k]
            self.end = G.advance(start, s)
            if s["kind"] in G.MOVES:
                self.path = _Path(s, start)
        self.t_seg = self.d_seek = None

    # ------------------------------------------------------------------ phụ
    def _fail(self, code, msg) -> Output:
        self.state, self.error_code, self.detail = FAILED, code, msg
        return Output(0.0, 0.0, FAILED, msg)

    def pose(self, odom):
        return G.compose(self.T, odom)

    def _tracking(self) -> bool:
        return self.mode == "dock" and (self.state in (SETTLE, YAW_FIX, NUDGE) or
                                        (self.state == RUN and self.k < len(self.segs) and self.segs[self.k]["kind"] == "track"))

    def _update(self, now, odom, pts):
        """Sửa T theo mốc. Lần đầu thấy mốc sửa mạnh, sau đó sửa từ từ để nhiễu một lần quét không làm xe giật."""
        self.fix = None
        step = math.hypot(odom[0] - self.odom_fix[0], odom[1] - self.odom_fix[1])
        self.d_fix += step; self.d_all += step
        self.odom_fix = odom
        if pts is None or self.mode != "dock":
            return
        p = self.pose(odom)
        gate = (0.6, math.radians(25)) if self.locked < 3 else (0.15, math.radians(6))
        L = self.st["landmark"]
        if L["type"] == "reflectors":
            obs = LM.clusters(pts, float(L.get("ratio") or 3.0), float(L.get("width_m") or 0.08))
            f = LM.locate(obs, L["points"], p, *gate)
        else:
            obs, f = [], LM.measure(pts, self.st, p, *gate)
        self.fix = f
        if not f.ok:
            self.why = f.detail
            return
        self.any_fix = True
        self.last_seen = list(f.seen)
        g = 0.6 if self.locked < 3 else 0.25
        if f.kind == "partial":
            g *= 0.5
        if f.pairs:                                          # 5.5.1: gộp nhiều lần quét trên quãng vừa chạy
            self.win.add(self.d_all, odom, f.pairs)
            if f.kind == "full":
                self.ext.add(obs, f.pose, L["points"], float(L.get("half_width_m") or 1.0))
            r = self.win.solve(self.T, self.d_all) if self.win.scans() >= 4 else None
            if r is not None and math.hypot(*(a - b for a, b in zip(G.compose(r[0], odom)[:2], f.pose[:2]))) < 0.06:
                f.pose, g = G.compose(r[0], odom), 0.5
        q = (p[0] + g * (f.pose[0] - p[0]), p[1] + g * (f.pose[1] - p[1]), p[2] + g * G.wrap(f.pose[2] - p[2]))
        self.T = G.compose(q, G.inverse(odom))
        if f.kind != "partial":
            self.locked += 1
        self.t_fix, self.d_fix = now, 0.0

    def expected_side_clear(self, pts, odom):
        """Bỏ các điểm thuộc giá hàng (nằm trong giá hoặc sát mặt giá) khỏi phép kiểm vật cản."""
        p, hw = self.pose(odom), max([float(self.st["landmark"].get("half_width_m") or 1.0)] + [abs(q["x"]) + 0.15 for q in self.st["landmark"]["points"]])
        out = []
        for q in pts:
            x, y = G.compose(p, (q[0], q[1], 0.0))[:2]
            if not (y > -0.06 and abs(x) <= hw + 0.3):
                out.append(q)
        return out

    def move_dir(self) -> int:
        """Hướng chạy hiện tại (+1 tới, -1 lùi, 0 đứng hoặc xoay)."""
        if self.state == RUN and self.path is not None:
            return self.path.d
        if self.state == RETRY_OUT:
            return -self.path.d
        return 0

    def bypass_rect(self, odom, gap: float = 0.10):
        """Dải sát mặt giá (khung xe) mà lớp an toàn được bỏ qua. Chỉ mở khi xe đã gần song song / thẳng hàng với chỗ dừng và ở cạnh giá; còn lại None."""
        if self.T is None:
            return None
        p, sp = self.pose(odom), G.stop_pose(self.st)
        if abs(G.wrap(p[2] - sp[2])) > math.radians(12) or abs(p[1] - sp[1]) > (0.25 if self.st["side"] in ("left", "right") else 2.0):
            return None
        side, d = self.st["side"], abs(p[1])
        if side in ("left", "right"):
            y0, y1 = self.half_w - 0.03, max(self.half_w, d + 0.45)
            y0 = max(y0, d - gap - 0.05 * self.half_len)     # chỉ từ gần mặt giá trở vào: người đứng giữa xe và giá vẫn bị thấy
            return (-self.half_len - 0.15, self.half_len + 0.15, y0, y1) if side == "left" else (-self.half_len - 0.15, self.half_len + 0.15, -y1, -y0)
        x0, x1 = max(self.half_len - 0.03, d - gap), d + 0.45
        w = max([float(self.st["landmark"].get("half_width_m") or 1.0)] + [abs(q["x"]) + 0.15 for q in self.st["landmark"]["points"]])
        return (x0, x1, -w, w) if side == "front" else (-x1, -x0, -w, w)

    # ------------------------------------------------------------------ vòng điều khiển
    def step(self, now: float, odom, pts=None, ready: Optional[bool] = None, obstacle: bool = False) -> Output:
        """pts: điểm lidar MỚI (khung xe) hoặc None khi chưa có lần quét mới."""
        if self.state in (IDLE, DONE, FAILED):
            return Output(0.0, 0.0, self.state, self.detail)
        if now - self.t0 > self.timeout_s:
            return self._fail("D05", f"quá {self.timeout_s:.0f} giây")
        self._update(now, odom, pts)
        p = self.pose(odom)
        if self.move_dir() and obstacle:
            self.obst_since = self.obst_since or now
            if now - self.obst_since > self.obstacle_timeout_s:
                return self._fail("D04", "vật cản trên đường vào quá lâu")
            return Output(0.0, 0.0, self.state, "tạm dừng: vật cản")
        self.obst_since = None

        if self.state == WAIT_READY:
            if ready:
                self.state = RUN
            elif now - self.t0 > self.ready_timeout_s:
                return self._fail("D01", "giá hàng chưa báo sẵn sàng (PIO)")
            else:
                return Output(0.0, 0.0, WAIT_READY, "chờ giá hàng báo sẵn sàng")
        if self.state == RUN:
            return self._run(now, odom, p, ready)
        if self.state == RETRY_OUT:
            return self._retry(now, odom, p)
        return self._finish(now, odom, p)

    def _run(self, now, odom, p, ready) -> Output:
        if self.k >= len(self.segs):
            if self.mode == "undock":
                self.state, self.detail = DONE, "đã ra khỏi giá"
                return Output(0.0, 0.0, DONE, self.detail)
            self.state, self.t_state, self._acc = SETTLE, now, []
            return Output(0.0, 0.0, SETTLE, "dừng đo")
        s, name = self.segs[self.k], f"đoạn {self.k + 1}/{len(self.segs)}"
        self.t_seg = self.t_seg or now
        if s["kind"] == "wait":
            if s.get("ready"):
                if ready:
                    self._next(self.k + 1, self.end)
                elif now - self.t_seg > self.ready_timeout_s:
                    return self._fail("D01", "không có tín hiệu sẵn sàng")
                return Output(0.0, 0.0, RUN, f"{name}: chờ tín hiệu")
            if now - self.t_seg >= float(s.get("seconds", 0)):
                self._next(self.k + 1, self.end)
            return Output(0.0, 0.0, RUN, f"{name}: chờ")
        if s["kind"] == "rotate":
            e = G.wrap(self.end[2] - p[2])
            total = math.radians(float(s.get("angle", 0.0)))
            if abs(total) > math.pi * 0.9 and e * total < 0 and abs(e) > math.pi / 2:
                e += math.copysign(2 * math.pi, total)       # xoay 180°: đi đúng chiều đã đặt
            if abs(e) < math.radians(0.4):
                self._next(self.k + 1, self.end)
                return Output(0.0, 0.0, RUN, f"{name}: xoay xong")
            w = _c(1.6 * e, -float(s.get("speed", 0.3)), float(s.get("speed", 0.3)))
            self.speed_cap = 0.05
            return Output(0.0, math.copysign(max(abs(w), 0.04), w), RUN, f"{name}: xoay còn {math.degrees(e):.0f}°")
        if s["kind"] == "track" and self.st["landmark"]["type"] != "qr" and self.mode == "dock":
            # Gương phẳng nhìn xiên thì tối, nên có thể phải chạy thêm một đoạn mới thấy. Chưa thấy: chạy chậm, có giới hạn quãng.
            if self.d_seek is None:
                self.d_seek = self.d_all
            if not self.any_fix and self.d_all - self.d_seek > self.SEEK_M:
                return self._fail("D02", "không thấy mốc: " + self.why)
            if self.any_fix and (self.d_fix > self.LOST_M or now - self.t_fix > self.LOST_S):
                return self._fail("D02", "mất mốc khi đang vào: " + self.why)
        ey, eyaw, kappa, r = self.path.project(p)
        vmax = _c(float(s.get("speed", 0.1)), 0.02, G.V_TRACK_MAX if s["kind"] == "track" else G.V_MAX)
        last = self.k + 1 >= len(self.segs) or self.segs[self.k + 1]["kind"] not in G.MOVES or G.direction(self.segs[self.k + 1]) != self.path.d
        d = self.path.d
        if s["kind"] == "track" and self.mode == "dock" and not self.any_fix:
            vmax = min(vmax, self.SEEK_V)
        if r <= (vmax * self.STOP_LEAD_S if not last else max(0.002, 0.02 * self.STOP_LEAD_S)):
            self._next(self.k + 1, self.end)
            return Output(0.0, 0.0, RUN, f"{name}: xong") if last else self._run(now, odom, p, ready)
        v = vmax
        nxt = None if last else _c(float(self.segs[self.k + 1].get("speed", 0.1)), 0.02, G.V_MAX)
        if last:
            v = min(v, max(0.015, math.sqrt(2 * 0.10 * max(0.0, r)), 0.015) if r > 0.05 else max(0.015, 0.9 * r))
        elif nxt < v:
            v = min(v, math.sqrt(nxt * nxt + 2 * 0.10 * max(0.0, r)))
        if abs(kappa) > 1e-6:
            v = min(v, G.W_MAX * 0.7 / abs(kappa))
        lim = math.radians(20)
        phi = -d * _c(math.atan2(ey, self.LOOK_M), -lim, lim)
        w = d * v * kappa + self.K_YAW * G.wrap(phi - eyaw) * _c(v / 0.08, 0.35, 1.0)
        self.speed_cap = vmax
        if self.k == 0 and abs(eyaw) > math.radians(25):
            return self._fail("D06", f"xe lệch hướng {math.degrees(eyaw):.0f}° khi bắt đầu")
        return Output(d * v, _c(w, -G.W_MAX, G.W_MAX), RUN, f"{name}: còn {max(0.0, r):.2f} m")

    def _err(self, p):
        """Sai lệch so với chỗ dừng: (dọc giá, khoảng cách tới giá, góc) và cùng độ lệch đó trong khung xe (tới, ngang)."""
        sp = G.stop_pose(self.st)
        e = G.compose(G.inverse(sp), p)
        return p[0] - sp[0], -(p[1] - sp[1]), e[2], e[0], e[1]

    def _finish(self, now, odom, p) -> Output:
        t, tx, ty, ta = self.st["tol"], *(float(self.st["tol"][k]) for k in ("x_mm", "y_mm", "yaw_deg"))
        tx, ty, ta = tx / 1000, ty / 1000, math.radians(ta)
        self.speed_cap = 0.05
        if self.state == SETTLE:
            if now - self.t_state < 0.5:                     # chờ xe đứng hẳn
                self._acc = []
                return Output(0.0, 0.0, SETTLE, "chờ xe đứng yên")
            if self.fix is not None and self.fix.ok and self.fix.kind != "partial":
                self._acc.append(self.fix)
            if len(self._acc) < 10 and now - self.t_state < 3.0:
                return Output(0.0, 0.0, SETTLE, f"đo {len(self._acc)}/10")
            if len(self._acc) < 4:
                return self._fail("D02", "không đo được mốc khi kiểm tra: " + (f"chỉ thấy tấm {self.last_seen[0]}, cần ít nhất 2" if self.last_seen else self.why))
            n = len(self._acc)
            m = tuple(sum(f.pose[i] for f in self._acc) / n for i in range(2)) + (
                p[2] + sum(G.wrap(f.pose[2] - p[2]) for f in self._acc) / n,)
            self.T = G.compose(m, G.inverse(odom))
            ex, ey, ea, fwd, lat = self._err(m)
            self.seen = max((f.seen for f in self._acc), key=len)
            self.result = {"x_mm": round(ex * 1000, 1), "y_mm": round(ey * 1000, 1), "yaw_deg": round(math.degrees(ea), 2), "retries": self.retries,
                           "seen": self.seen, "n": n, "extra": self.ext.list()}
            if abs(ex) <= tx and abs(ey) <= ty and abs(ea) <= ta:
                self.state, self.detail = DONE, "đạt sai số"
                return Output(0.0, 0.0, DONE, self.detail)
            side = self.st["side"] in ("left", "right")
            tf, tl = (tx, ty) if side else (ty, tx)          # sai số theo hướng tới và theo hướng ngang của XE
            if abs(ea) > ta * 0.8 and abs(lat) <= tl and self._yaws < 5:
                self._yaws += 1
                self.state, self.t_state, self._yf = YAW_FIX, now, None
                return Output(0.0, 0.0, YAW_FIX, "chỉnh góc")
            if abs(lat) <= tl and abs(ea) <= ta and self._nudges < 6:
                self._nudges += 1
                self.state, self.t_state, self._n0, self._nd = NUDGE, now, p, -fwd
                return Output(0.0, 0.0, NUDGE, f"nhích {-fwd * 1000:.0f} mm")
            if self.retries >= int(t["retries"]):
                return self._fail("D03", f"lệch dọc {ex * 1000:.0f} mm, cách giá {ey * 1000:+.0f} mm, góc {math.degrees(ea):.2f}° sau {self.retries} lần vào lại")
            self.retries += 1
            self._nudges = self._yaws = 0
            self.k = len(self.segs) - 1
            seg = self.segs[self.k]
            back = _c(abs(float(seg.get("dist", 0.5))), 0.5, 0.8)      # ngắn hơn 0,5 m thì không đủ quãng để sửa lệch ngang
            self.segs = self.segs[:-1] + [{**seg, "dist": back}]
            start = G.compose(G.stop_pose(self.st), G.inverse(G.advance((0.0, 0.0, 0.0), self.segs[-1])))
            self._next(self.k, start)
            self.state = RETRY_OUT
            return Output(0.0, 0.0, RETRY_OUT, f"vào lại lần {self.retries}")
        if self.state == YAW_FIX:
            e = G.wrap(G.stop_pose(self.st)[2] - p[2])
            if abs(e) <= ta * 0.35 or now - self.t_state > 8.0:
                self.state, self.t_state, self._acc = SETTLE, now, []
                return Output(0.0, 0.0, SETTLE, "đo lại sau khi chỉnh góc")
            w = _c(1.5 * e, -0.06, 0.06)
            return Output(0.0, math.copysign(max(abs(w), 0.02), w), YAW_FIX, f"chỉnh góc {math.degrees(e):.2f}°")
        # NUDGE: nhích theo hướng xe, dừng sớm một chút vì động cơ còn trôi
        q = G.compose(G.inverse(self._n0), p)
        r = self._nd - q[0]
        if r * self._nd <= 0 or abs(r) <= 0.0015 or now - self.t_state > 8.0:
            self.state, self.t_state, self._acc = SETTLE, now, []
            return Output(0.0, 0.0, SETTLE, "đo lại sau khi nhích")
        e = G.wrap(G.stop_pose(self.st)[2] - p[2])
        return Output(math.copysign(_c(0.8 * abs(r), 0.012, 0.03), r), _c(1.2 * e, -0.1, 0.1), NUDGE, f"nhích còn {r * 1000:.0f} mm")

    def _retry(self, now, odom, p) -> Output:
        """Đi ngược đoạn bám mốc tới đầu đoạn, bám sẵn đường thẳng của nó để lần vào sau đã ngay ngắn."""
        a = self.start
        e = G.compose(G.inverse(a), p)                       # khung đầu đoạn: x dọc đoạn
        d = self.path.d
        r = e[0] * d
        if r <= 0.01:
            self.state, self.path.i, self.t_seg = RUN, 0, None
            self.path = _Path(self.segs[self.k], a)
            return Output(0.0, 0.0, RUN, "vào lại")
        v = -d * _c(0.8 * r, 0.03, 0.10)
        phi = d * _c(math.atan2(e[1], 0.30), -math.radians(15), math.radians(15))      # đang chạy ngược: dấu đảo so với lúc vào
        self.speed_cap = 0.10
        return Output(v, _c(self.K_YAW * G.wrap(phi - e[2]), -0.3, 0.3), RETRY_OUT, f"đi ngược ra, còn {r:.2f} m")
