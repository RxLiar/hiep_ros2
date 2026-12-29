import math
import os
import yaml
import numpy as np

from PyQt6.QtWidgets import QWidget
from PyQt6.QtGui import (
    QPainter,
    QColor,
    QImage,
    QPen,
    QBrush,
    QPolygon,
    QPixmap,
    QFont,
    QPainterPath,   # FIX 1: thêm QPainterPath cho _draw_nav_path()
)
from agv_hmi.core.map_editor import MapEditor, snap_angle, WALL, FREE, UNKNOWN
from agv_hmi.ui import route_style as RS
from PyQt6.QtCore import Qt, QEvent, QPoint, QPointF, QRectF, QLineF, QTimer, pyqtSignal
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc
from agv_hmi.ui.v5.theme import qc, qn  # noqa: F401
#                                               ^^^^^ FIX 2: thêm QRectF, bỏ inline import trong _draw_robot()


ROBOT_L = 1.800
ROBOT_W = 0.700

C_BG         = qn(13,  17,  23)
C_ROBOT_FILL = qn(55,  138, 221, 200)
C_ROBOT_EDGE = qn(255, 255, 255, 220)
C_ARROW      = qn(248, 81,  73)
C_SCAN       = qn(50,  220, 120, 150)
C_GOAL_DONE  = qn(63,  185, 80)
C_GOAL_CURR  = qn(88,  166, 255)
C_GOAL_END   = qn(248, 81,  73)
C_POSE_EST   = qn(230, 179, 65,  200)
C_NAV_PATH   = qn(63,  185, 80,  180)

# Map palette (soft, high-contrast walls)
C_MAP_UNKNOWN = (30, 35, 44)
C_MAP_FREE    = (232, 236, 242)
C_MAP_OCC     = (17, 21, 28)
C_WALL        = qn(17, 21, 28)
C_GRID_MINOR  = qn(0, 0, 0, 22)
C_GRID_MAJOR  = qn(0, 0, 0, 55)
C_MEASURE     = qn(255, 196, 61)

LIVE = {"path": ""}                 # 5.5.5: bản đồ xe đang chạy (LiveMap ghi)


def off_live(path: str) -> bool:
    """Bản đồ đang hiện KHÁC bản đồ xe đang chạy. Chưa biết một trong hai thì coi là không khác."""
    if not path or not LIVE["path"]:
        return False
    from agv_hmi.core.map_match import same_file
    return not same_file(path, LIVE["path"])


MODE_GOAL = "goal"
MODE_POSE = "pose"
MODE_MEASURE = "measure"
MODE_ZONE = "zone"
MODE_EDIT = "edit"                 # 4.9.0: manual map editing (brush / eraser / line / rectangle)

EDIT_TOOLS = ("wall", "erase", "unknown", "line", "rect_clear", "rect_wall")
_EDIT_VALUE = {"wall": WALL, "erase": FREE, "unknown": UNKNOWN}
_EDIT_COLOR = {"wall": qn(240, 246, 252, 230), "erase": qn(63, 185, 80, 230),
               "unknown": qn(139, 148, 158, 230), "line": qn(248, 81, 73, 230),
               "rect_clear": qn(63, 185, 80, 230), "rect_wall": qn(248, 81, 73, 230)}


class MapWidget(QWidget):
    goal_selected    = pyqtSignal(float, float)
    pose_estimate_set = pyqtSignal(float, float, float)
    zones_changed = pyqtSignal()
    edit_state_changed = pyqtSignal(bool, bool)     # can_undo, can_redo
    edit_ended = pyqtSignal()                       # the grid was replaced while editing: editing stopped

    def __init__(self):
        super().__init__()

        self._origin_x   = 0.0
        self._origin_y   = 0.0
        self._resolution = 0.05
        self._map_w      = 0
        self._map_h      = 0
        self._pixmap: QPixmap | None = None

        self.map_path  = ""                 # 5.5.5: tệp đang hiện; "" = vẽ từ /map
        self.robot_x   = 0.0
        self.robot_y   = 0.0
        self.robot_yaw = 0.0

        self._scan_pts:  list[tuple[float, float]]        = []
        self._waypoints: list[tuple[float, float, str]]   = []
        self._pose_est:  tuple[float, float, float] | None = None
        self._nav_path:  list[tuple[float, float]]        = []

        self._mode = MODE_GOAL

        # Clean-map data (cell coordinates, row 0 = lowest y)
        self._grid: np.ndarray | None = None
        self._segments: list[tuple[float, float, float, float]] = []
        self._wall_thickness_m = 0.10
        self._follow = False
        self._show_grid = True
        self._show_minimap = True
        self._measure_pts: list[tuple[float, float]] = []
        self._zones: list[dict] = []            # {'kind': 'keepout'|'slow', 'pts': [[x, y], ...]}
        self._zone_draft: list[tuple[float, float]] = []
        self._zone_kind = "keepout"
        self._robot_len = ROBOT_L
        self._robot_wid = ROBOT_W
        self._robot_cx = 0.0
        self._safety: dict | None = None

        # manual map editing (4.9.0)
        self._editor: MapEditor | None = None
        self._edit_tool = "wall"
        self._edit_brush_m = 0.10
        self._edit_snap = False
        self._edit_drag: tuple[float, float] | None = None      # start (cell coords) of a line / rectangle
        self._edit_cur: tuple[float, float] | None = None       # mouse position (cell coords)
        self._edit_stroking = False
        self._edit_last: tuple[float, float] | None = None
        self._measure_multi = False
        self._cursor_world: tuple[float, float] | None = None
        self._render_timer = QTimer(self)
        self._render_timer.setSingleShot(True)
        self._render_timer.timeout.connect(self._do_render)

        self._zoom      = 1.0
        self._pan_x     = 0.0
        self._pan_y     = 0.0
        self._drag_start = None
        self._pan_start  = (0.0, 0.0)

        self._pose_dragging    = False
        self._pose_drag_origin: tuple[float, float] | None = None

        self.setMinimumSize(400, 300)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.FocusPolicy.WheelFocus)

    # ── Public API ──────────────────────────────────────────────────

    def set_mode(self, mode: str):
        self._mode = mode
        self.setCursor(
            Qt.CursorShape.CrossCursor if mode in (MODE_POSE, MODE_MEASURE, MODE_ZONE, MODE_EDIT)
            else Qt.CursorShape.ArrowCursor
        )
        if mode != MODE_EDIT:
            self._edit_drag = None
            self._edit_cur = None
        if mode != MODE_MEASURE:
            self._measure_pts = []
        if mode != MODE_ZONE:
            self._zone_draft = []
        self.update()

    # ── Robot size / safety overlay ─────────────────────────────────

    def set_robot_size(self, length_m: float, width_m: float, center_x_m: float = 0.0):
        """Footprint used when drawing the robot (centre offset from base_link, + forward)."""
        self._robot_len, self._robot_wid, self._robot_cx = float(length_m), float(width_m), float(center_x_m)
        self.update()

    def set_safety_overlay(self, profile: dict | None):
        """Draw the STOP / SAFETY rectangles around the robot (None hides them)."""
        self._safety = profile
        self.update()

    # ── Zones (keep-out / slow) ─────────────────────────────────────

    def begin_zone(self, kind: str):
        self._zone_kind = kind
        self._zone_draft = []
        self.set_mode(MODE_ZONE)
        self.setFocus()

    def undo_zone(self):
        if self._zone_draft:
            self._zone_draft = []
        elif self._zones:
            self._zones.pop()
        self.zones_changed.emit()
        self.update()

    def get_zones(self) -> list[dict]:
        return [dict(z, pts=[list(p) for p in z["pts"]]) for z in self._zones]

    def set_zones(self, zones: list[dict]):
        self._zones = [dict(z) for z in zones]
        self.update()

    def event(self, ev):
        """The window has a global Esc shortcut (leave focus mode). While a drag or a measurement is
        open, Esc must reach this widget first, so claim it (ShortcutOverride)."""
        if ev.type() == QEvent.Type.ShortcutOverride and ev.key() == Qt.Key.Key_Escape:
            if ((self._mode == MODE_EDIT and self._editor is not None and self._edit_drag is not None)
                    or (self._mode == MODE_MEASURE and self._measure_pts)):
                ev.accept()
                return True
        return super().event(ev)

    def keyPressEvent(self, ev):
        if self._mode == MODE_EDIT and self._editor is not None:
            ctrl = bool(ev.modifiers() & Qt.KeyboardModifier.ControlModifier)
            shift = bool(ev.modifiers() & Qt.KeyboardModifier.ShiftModifier)
            if ctrl and ev.key() == Qt.Key.Key_Z:
                self.edit_redo() if shift else self.edit_undo()
                return
            if ctrl and ev.key() == Qt.Key.Key_Y:
                self.edit_redo()
                return
            if ev.key() == Qt.Key.Key_Escape:
                self._edit_drag = None
                self.update()
                return
        if self._mode == MODE_MEASURE and ev.key() == Qt.Key.Key_Escape:
            self.clear_measure()
            return
        if ev.key() == Qt.Key.Key_Escape and self._mode == MODE_ZONE:
            self._zone_draft = []
            self.set_mode(MODE_GOAL)
            return
        super().keyPressEvent(ev)

    def mouseDoubleClickEvent(self, ev):
        if self._mode == MODE_ZONE and ev.button() == Qt.MouseButton.LeftButton:
            if len(self._zone_draft) >= 3:
                self._zones.append({"kind": self._zone_kind, "pts": [list(p) for p in self._zone_draft]})
                self.zones_changed.emit()
            self._zone_draft = []
            self.set_mode(MODE_GOAL)
            return
        super().mouseDoubleClickEvent(ev)

    def _draw_zones(self, painter: QPainter):
        painter.save()
        for z in self._zones:
            keep = z["kind"] == "keepout"
            col = qn(248, 81, 73) if keep else qn(240, 136, 62)
            poly = QPolygon([QPoint(int(x), int(y)) for x, y in (self._w2px(px, py) for px, py in z["pts"])])
            painter.setPen(QPen(col, max(1.5, 2 / self._zoom)))
            fill = QColor(col); fill.setAlpha(70)
            painter.setBrush(QBrush(fill))
            painter.drawPolygon(poly)
        if self._zone_draft:
            col = qn(248, 81, 73) if self._zone_kind == "keepout" else qn(240, 136, 62)
            pts = [QPointF(*self._w2px(x, y)) for x, y in self._zone_draft]
            painter.setPen(QPen(col, max(1.5, 2 / self._zoom), Qt.PenStyle.DashLine))
            for a, b in zip(pts, pts[1:]):
                painter.drawLine(a, b)
            painter.setBrush(QBrush(col)); painter.setPen(Qt.PenStyle.NoPen)
            for pt in pts:
                painter.drawEllipse(pt, max(2.0, 4 / self._zoom), max(2.0, 4 / self._zoom))
        painter.restore()

    # ── View options ────────────────────────────────────────────────

    def set_follow(self, on: bool):
        self._follow = bool(on)
        if on:
            self._center_on_robot()
        self.update()

    def set_show_grid(self, on: bool):
        self._show_grid = bool(on)
        self.update()

    def set_show_minimap(self, on: bool):
        self._show_minimap = bool(on)
        self.update()

    def get_grid(self):
        """(grid int16 [h,w] row0=lowest y, resolution, origin_x, origin_y) or None."""
        if self._grid is None:
            return None
        return self._grid.copy(), self._resolution, self._origin_x, self._origin_y

    def set_grid(self, grid: np.ndarray, resolution: float, origin_x: float,
                 origin_y: float, segments=None, wall_thickness_m: float = 0.10,
                 reset_view: bool = False):
        """Show an occupancy grid (optionally with vector wall segments on top)."""
        self._abort_edit()                 # the array being edited is replaced
        h, w = grid.shape
        first = self._pixmap is None
        self._grid = grid.astype(np.int16)
        self._segments = list(segments or [])
        self._wall_thickness_m = wall_thickness_m
        self._resolution, self._origin_x, self._origin_y = float(resolution), float(origin_x), float(origin_y)
        self._map_w, self._map_h = w, h
        self._render_grid()
        if reset_view or first:
            self._reset_view()
        self.update()

    def _render_grid(self):
        data = self._grid
        h, w = data.shape
        img = np.empty((h, w, 3), dtype=np.uint8)
        img[:] = C_MAP_UNKNOWN
        img[data == 0] = C_MAP_FREE
        occ = data > 50
        if self._segments:
            from agv_hmi.core.map_cleaner import rasterize_segments
            covered = rasterize_segments(
                data.shape, self._segments,
                self._wall_thickness_m / self._resolution + 2.0)
            img[occ & covered] = C_MAP_FREE      # vector walls are drawn on top
            img[occ & ~covered] = C_MAP_OCC
        else:
            img[occ] = C_MAP_OCC
        img = np.ascontiguousarray(np.flipud(img))
        qimg = QImage(img.data, w, h, w * 3, QImage.Format.Format_RGB888).copy()
        self._pixmap = QPixmap.fromImage(qimg)

    def update_nav_path(self, pts: list[tuple[float, float]]):
        """Cập nhật đường path Nav2 sẽ đi (world coordinates)."""
        self._nav_path = pts
        self.update()

    def clear_nav_path(self):
        """Xoá đường path Nav2."""
        self._nav_path = []
        self.update()

    def update_map(self, msg, reset_view: bool = False):
        first_map = self._pixmap is None

        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0:
            return

        self.map_path = ""
        self._origin_x   = float(msg.info.origin.position.x)
        self._origin_y   = float(msg.info.origin.position.y)
        self._resolution = float(msg.info.resolution)
        self._map_w      = w
        self._map_h      = h

        data = np.array(msg.data, dtype=np.int16).reshape((h, w))
        self._segments = []
        self.set_grid(data, self._resolution, self._origin_x, self._origin_y,
                      reset_view=(reset_view or first_map))

    def load_map_file(self, yaml_path: str):
        with open(yaml_path, "r", encoding="utf-8") as f:
            meta = yaml.safe_load(f)

        pgm = meta.get("image", "")
        if not os.path.isabs(pgm):
            pgm = os.path.join(os.path.dirname(yaml_path), pgm)

        raw = QImage(pgm).convertToFormat(QImage.Format.Format_Grayscale8)
        if raw.isNull():
            print(f"[MapWidget] Không đọc được: {pgm}")
            return

        self._resolution = float(meta.get("resolution", 0.05))
        origin           = meta.get("origin", [0.0, 0.0, 0.0])
        self._origin_x   = float(origin[0])
        self._origin_y   = float(origin[1])

        negate    = int(meta.get("negate", 0))
        w, h      = raw.width(), raw.height()

        ptr = raw.constBits()
        ptr.setsize(raw.sizeInBytes())
        arr = np.frombuffer(ptr, dtype=np.uint8).reshape(
            (h, raw.bytesPerLine()))[:, :w].copy()
        if negate:
            arr = 255 - arr

        # PGM -> occupancy (-1 / 0 / 100). The file is stored top-down, the grid
        # has row 0 at the lowest y, so flip once here.
        occ_t = float(meta.get("occupied_thresh", 0.65))
        free_t = float(meta.get("free_thresh", 0.196))
        p_occ = (255 - arr.astype(np.float32)) / 255.0
        grid = np.full((h, w), -1, dtype=np.int16)
        grid[p_occ < free_t] = 0
        grid[p_occ > occ_t] = 100
        grid = np.ascontiguousarray(np.flipud(grid))

        self.map_path = str(yaml_path)
        from agv_hmi.core.map_io import load_walls
        from agv_hmi.core.zones import load_zones
        segs, thick = load_walls(yaml_path)
        self._zones = load_zones(os.path.splitext(yaml_path)[0])
        self._measure_pts = []
        self.set_grid(grid, self._resolution, self._origin_x, self._origin_y,
                      segments=segs, wall_thickness_m=thick, reset_view=True)

    def clear_map(self):
        self._abort_edit()
        self._pixmap     = None
        self._grid       = None
        self._segments   = []
        self._zones      = []
        self._zone_draft = []
        self._measure_pts = []
        self._map_w      = 0
        self._map_h      = 0
        self._scan_pts   = []
        self._waypoints  = []
        self._pose_est   = None
        self._nav_path   = []    # FIX 4: xoá path khi load map mới
        self._zoom       = 1.0
        self._pan_x      = 0.0
        self._pan_y      = 0.0
        self.update()

    def update_pose(self, x: float, y: float, yaw: float):
        self.robot_x   = float(x)
        self.robot_y   = float(y)
        self.robot_yaw = float(yaw)
        if self._follow and self._drag_start is None and not off_live(self.map_path):
            self._center_on_robot()
        self.update()

    def _center_on_robot(self):
        if self._map_w <= 0:
            return
        px, py = self._w2px(self.robot_x, self.robot_y)
        s = self._zoom
        self._pan_x = self.width() / 2 - px * s
        self._pan_y = self.height() / 2 - py * s

    def update_scan(self, scan_pts: list[tuple[float, float]]):
        self._scan_pts = scan_pts
        self.update()

    def set_waypoints(self, wps: list[tuple]):
        """wps: (x, y, label) hoặc (x, y, label, name). Phần tử thứ 4 là tên hiển thị (tuỳ chọn)."""
        self._waypoints = wps
        self._wp_status = {}
        self.update()

    # 4.23 — mũi tên hướng robot tại từng điểm: (x, y, yaw, cố_định, dừng, docking)
    _wp_headings: list = []

    def set_waypoint_headings(self, items):
        self._wp_headings = list(items or [])
        self.update()

    # 5.5 — điểm nhận hàng: đường vào (xanh), đường ra (tím), thân xe lúc đỗ, gương (cam)
    _stn_shapes: list = []

    def set_station_paths(self, items):
        self._stn_shapes = list(items or [])
        self.update()

    def _draw_stations(self, painter):
        if not self._stn_shapes:
            return
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        k = 1.0 / max(self._zoom, 1e-6)
        P = lambda q: QPointF(*self._w2px(*q))  # noqa: E731
        for s in self._stn_shapes:
            pen = QPen(qc("#1475BC"), 1.6); pen.setCosmetic(True); painter.setPen(pen); painter.setBrush(QColor(20, 117, 188, 46))
            painter.drawPolygon(*[P(q) for q in s["body"]]); painter.setBrush(Qt.BrushStyle.NoBrush)
            for key, col in (("exit", "#8A63D2"), ("entry", "#1475BC")):
                pen = QPen(qc(col), 3.2); pen.setCosmetic(True); painter.setPen(pen)
                painter.drawPolyline(*[P(q) for q in s[key]])
            painter.setBrush(QColor("#FFFFFF")); painter.drawEllipse(P(s["entry"][0]), 5 * k, 5 * k)
            painter.setPen(Qt.PenStyle.NoPen); painter.setBrush(QColor("#FFB020"))
            for q in s["mirrors"]:
                painter.drawEllipse(P(q), 3.4 * k, 3.4 * k)
        painter.restore()

    def _draw_headings(self, painter):
        if not self._wp_headings:
            return
        painter.save()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        k = 1.0 / max(self._zoom, 1e-6)           # painter đã nhân zoom: giữ cỡ mũi tên cố định trên màn hình
        L, head, half = 48.0 * k, 10.0 * k, 6.0 * k
        for x, y, yaw, fixed, stop, dock in self._wp_headings:
            px, py = self._w2px(x, y)
            # trục y màn hình hướng XUỐNG -> đảo dấu sin (chỗ hay gây nhầm chiều quay)
            hx, hy = math.cos(yaw), -math.sin(yaw)
            ex, ey = px + L * hx, py + L * hy
            col = qc("#F59E0B") if dock else qc("#06B6D4") if fixed else qn(100, 116, 139, 230)
            pen = QPen(col, 2.6 if fixed or dock else 1.8)
            pen.setCosmetic(True)
            if not fixed and not dock:
                pen.setStyle(Qt.PenStyle.DashLine)
            painter.setPen(pen)
            painter.drawLine(QPointF(px, py), QPointF(ex, ey))
            pen.setStyle(Qt.PenStyle.SolidLine)
            painter.setPen(pen)
            for sg in (1, -1):                       # đầu mũi tên
                painter.drawLine(QPointF(ex, ey), QPointF(ex - head * hx + sg * half * -hy, ey - head * hy + sg * half * hx))
            if not stop:                            # điểm đi qua: chấm ở đầu mũi tên
                painter.setBrush(col)
                painter.drawEllipse(QPointF(ex, ey), 2.2 * k, 2.2 * k)
                painter.setBrush(Qt.BrushStyle.NoBrush)
            if dock:                                # docking: vạch chấm = hướng LÙI vào (ngược đầu xe)
                pen2 = QPen(col, 1.8, Qt.PenStyle.DotLine)
                pen2.setCosmetic(True)
                painter.setPen(pen2)
                painter.drawLine(QPointF(px, py), QPointF(px - 1.8 * L * hx, py - 1.8 * L * hy))
        painter.restore()

    # 4.19 — lớp đồ thị chung ACS (nút + làn), vẽ mờ dưới lộ trình; None/[] = tắt
    _acs_nodes: list = []
    _acs_edges: list = []

    def set_acs_overlay(self, nodes, edges):
        self._acs_nodes = list(nodes or [])
        self._acs_edges = list(edges or [])
        self.update()

    def _draw_acs_overlay(self, painter: QPainter):
        if not self._acs_nodes:
            return
        k = 1.0 / max(self._zoom, 1e-6)
        pos = {}
        for n in self._acs_nodes:
            try:
                pos[str(n["id"])] = self._w2px(float(n["x"]), float(n["y"]))
            except (KeyError, TypeError, ValueError):
                continue
        painter.save()
        pen = QPen(qn(45, 212, 191, 170), max(1.0, 2.0 * k))
        pen.setStyle(Qt.PenStyle.DashLine)
        painter.setPen(pen)
        for e in self._acs_edges:
            a, b = pos.get(str(e.get("u"))), pos.get(str(e.get("v")))
            if a and b:
                if e.get("forbidden"):
                    painter.setPen(QPen(qn(239, 68, 68, 160), max(1.0, 2.0 * k), Qt.PenStyle.DotLine))
                    painter.drawLine(QPointF(*a), QPointF(*b))
                    painter.setPen(pen)
                else:
                    painter.drawLine(QPointF(*a), QPointF(*b))
        from agv_hmi.core.acs_graph import ACS_TO_HMI
        r = max(3.0, 5.0 * k)
        fnt = QFont()
        fnt.setPixelSize(max(6, int(8 * k)))
        painter.setFont(fnt)
        for n in self._acs_nodes:
            p = pos.get(str(n.get("id")))
            if not p:
                continue
            col = RS.TYPE_COLOR.get(ACS_TO_HMI.get(str(n.get("type")), "work"), RS.TYPE_COLOR["work"])
            painter.setBrush(QBrush(qn(255, 255, 255, 200)))
            painter.setPen(QPen(col, max(1.0, 2.0 * k)))
            painter.drawEllipse(QPointF(*p), r, r)
            painter.setPen(QPen(qn(45, 212, 191, 220)))
            painter.drawText(QPointF(p[0] + r * 1.3, p[1] - r * 1.1), str(n.get("label") or n.get("id")))
        painter.restore()

    def clear_waypoints(self):
        self._waypoints = []
        self._wp_selected = -1
        self._wp_status = {}
        self.update()

    # 4.13 — lớp "đường đi lộ trình" (mặc định TẮT để các trang khác không đổi hình dạng)
    _wp_overlay = False
    _wp_selected = -1
    _wp_status: dict = {}

    def set_waypoint_status(self, idx: int, status: str):
        """Tiến độ chạy của một waypoint: pending | moving | task | done | stuck (vẽ vòng/✓ quanh ký hiệu)."""
        st = dict(self._wp_status)
        if status in ("", "pending"):
            st.pop(int(idx), None)
        else:
            st[int(idx)] = status
        self._wp_status = st
        self.update()

    def clear_waypoint_status(self):
        self._wp_status = {}
        self.update()

    def set_route_overlay(self, on: bool):
        """Bật/tắt đường nối + mũi tên + khoảng cách giữa các waypoint."""
        self._wp_overlay = bool(on)
        self.update()

    def set_selected_waypoint(self, idx: int):
        """Đánh dấu waypoint đang chọn (-1 = không)."""
        self._wp_selected = int(idx)
        self.update()

    def clear_pose_estimate(self):
        self._pose_est = None
        self.update()

    # ── Mouse events ────────────────────────────────────────────────

    def mousePressEvent(self, ev):
        if ev.button() == Qt.MouseButton.LeftButton:
            wx, wy = self._widget_to_world(ev.pos().x(), ev.pos().y())
            if self._mode == MODE_ZONE:
                self._zone_draft.append((wx, wy))
                self.update()
            elif self._mode == MODE_MEASURE:
                if not self._measure_multi and len(self._measure_pts) >= 2:
                    self._measure_pts = []
                if len(self._measure_pts) < 60:
                    self._measure_pts.append((wx, wy))
                self.update()
            elif self._mode == MODE_EDIT and self._editor is not None:
                self.setFocus()
                self._edit_press(wx, wy)
            elif self._mode == MODE_POSE:
                self._pose_drag_origin = (wx, wy)
                self._pose_dragging    = True
                self._pose_est         = (wx, wy, 0.0)
            else:
                self.goal_selected.emit(wx, wy)

        elif ev.button() == Qt.MouseButton.RightButton:
            self._drag_start = ev.pos()
            self._pan_start  = (self._pan_x, self._pan_y)
            self.setCursor(Qt.CursorShape.ClosedHandCursor)

    def mouseMoveEvent(self, ev):
        if self._mode in (MODE_EDIT, MODE_MEASURE) and self._pixmap is not None:
            wx, wy = self._widget_to_world(ev.pos().x(), ev.pos().y())
            self._cursor_world = (wx, wy)
            if self._mode == MODE_EDIT and self._editor is not None:
                self._edit_move(wx, wy)
            self.update()
        if self._drag_start is not None:
            dx = ev.pos().x() - self._drag_start.x()
            dy = ev.pos().y() - self._drag_start.y()
            self._pan_x = self._pan_start[0] + dx
            self._pan_y = self._pan_start[1] + dy
            self.update()

        elif self._pose_dragging and self._pose_drag_origin:
            ox, oy = self._pose_drag_origin
            cx, cy = self._widget_to_world(ev.pos().x(), ev.pos().y())
            yaw    = math.atan2(cy - oy, cx - ox)
            self._pose_est = (ox, oy, yaw)
            self.update()

    def mouseReleaseEvent(self, ev):
        if ev.button() == Qt.MouseButton.RightButton:
            self._drag_start = None
            self.setCursor(
                Qt.CursorShape.CrossCursor if self._mode == MODE_POSE
                else Qt.CursorShape.ArrowCursor
            )
        elif ev.button() == Qt.MouseButton.LeftButton and self._mode == MODE_EDIT and self._editor is not None:
            self._edit_release()
        elif ev.button() == Qt.MouseButton.LeftButton and self._pose_dragging:
            self._pose_dragging = False
            if self._pose_est:
                x, y, yaw = self._pose_est
                self.pose_estimate_set.emit(x, y, yaw)

    def wheelEvent(self, ev):
        factor = 1.15 if ev.angleDelta().y() > 0 else 1 / 1.15
        mx, my = ev.position().x(), ev.position().y()
        self._pan_x = mx + (self._pan_x - mx) * factor
        self._pan_y = my + (self._pan_y - my) * factor
        self._zoom  = max(0.1, min(self._zoom * factor, 30.0))
        self.update()

    def resizeEvent(self, ev):
        if self._pixmap is not None:
            self._reset_view()

    # ── Paint ───────────────────────────────────────────────────────

    def paintEvent(self, ev):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, False)
        painter.fillRect(self.rect(), qn(13, 17, 23))

        if self._pixmap is None or self._pixmap.isNull():
            painter.setPen(QPen(qn(139, 148, 158)))
            fnt = QFont()
            fnt.setPixelSize(14)
            painter.setFont(fnt)
            painter.drawText(
                self.rect(),
                Qt.AlignmentFlag.AlignCenter,
                T("Chưa có bản đồ"),
            )
            return

        bs = self._base_scale()
        pw = int(self._map_w * bs)
        ph = int(self._map_h * bs)

        painter.save()
        painter.translate(self._pan_x, self._pan_y)
        painter.scale(self._zoom, self._zoom)

        painter.drawPixmap(0, 0, pw, ph, self._pixmap)

        self._draw_grid_lines(painter, bs)
        self._draw_wall_vectors(painter, bs)
        self._draw_zones(painter)
        off = off_live(self.map_path)     # 5.5.5: xe đang ở bản đồ khác (tầng khác): toạ độ xe không có nghĩa trên bản đồ này
        if not off:
            self._draw_scan(painter)
        self._draw_nav_path(painter)      # vẽ path trước waypoints để WP nằm trên
        self._draw_acs_overlay(painter)   # 4.19: đồ thị chung ACS (mờ, dưới lộ trình)
        self._draw_waypoints(painter)
        self._draw_stations(painter)                          # 5.5
        self._draw_headings(painter)          # 4.23
        self._draw_pose_estimate(painter)
        if not off:
            self._draw_robot(painter, bs)

        self._draw_measure(painter)
        self._draw_edit_overlay(painter, bs)
        painter.restore()
        self._draw_cursor_readout(painter)

        self._draw_scale_bar(painter, bs)
        if self._show_minimap and not off:
            self._draw_minimap(painter)
        if off:
            self._draw_off_banner(painter)
        if self._mode == MODE_POSE:
            self._draw_pose_mode_banner(painter)

    # ── Draw helpers ────────────────────────────────────────────────

    def _draw_wall_vectors(self, painter: QPainter, bs: float):
        if not self._segments:
            return
        pen = QPen(C_WALL, max(1.0, self._wall_thickness_m / self._resolution * bs))
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        painter.save()
        painter.setPen(pen)
        h = self._map_h
        for x0, y0, x1, y1 in self._segments:
            painter.drawLine(QLineF((x0 + 0.5) * bs, (h - (y0 + 0.5)) * bs,
                                    (x1 + 0.5) * bs, (h - (y1 + 0.5)) * bs))
        painter.restore()

    def _draw_grid_lines(self, painter: QPainter, bs: float):
        if not self._show_grid or self._map_w <= 0:
            return
        step_px = bs / self._resolution            # 1 m in scene px
        if step_px * self._zoom < 14:              # too dense to be useful
            return
        painter.save()
        ox, oy = self._origin_x, self._origin_y
        wx0 = math.ceil(ox)
        wx1 = math.floor(ox + self._map_w * self._resolution)
        wy0 = math.ceil(oy)
        wy1 = math.floor(oy + self._map_h * self._resolution)
        top, bottom = 0.0, self._map_h * bs
        left, right = 0.0, self._map_w * bs
        for wx in range(wx0, wx1 + 1):
            painter.setPen(QPen(C_GRID_MAJOR if wx % 5 == 0 else C_GRID_MINOR, max(0.5, 1 / self._zoom)))
            px, _ = self._w2px(wx, oy)
            painter.drawLine(QLineF(px, top, px, bottom))
        for wy in range(wy0, wy1 + 1):
            painter.setPen(QPen(C_GRID_MAJOR if wy % 5 == 0 else C_GRID_MINOR, max(0.5, 1 / self._zoom)))
            _, py = self._w2px(ox, wy)
            painter.drawLine(QLineF(left, py, right, py))
        painter.restore()

    def _draw_measure(self, painter: QPainter):
        pts = self._measure_pts
        if not pts:
            return
        painter.save()
        px = [self._w2px(x, y) for x, y in pts]
        pen = QPen(C_MEASURE, max(1.5, 2.5 / self._zoom))
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(pen)
        painter.setBrush(QBrush(C_MEASURE))
        r = max(2.0, 4.0 / self._zoom)
        for x, y in px:
            painter.drawEllipse(QPointF(x, y), r, r)
        f = QFont()
        f.setPixelSize(max(8, int(14 / self._zoom)))
        f.setBold(True)
        painter.setFont(f)
        total = 0.0
        for i in range(1, len(px)):
            painter.drawLine(QPointF(*px[i - 1]), QPointF(*px[i]))
            dx, dy = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
            d = math.hypot(dx, dy)
            total += d
            txt = f"{d:.2f} m"
            if len(pts) == 2:                       # single segment: also show the components and the angle
                txt += f"  (Δx {dx:+.2f}, Δy {dy:+.2f}, {math.degrees(math.atan2(dy, dx)):.1f}°)"
            mx, my = (px[i - 1][0] + px[i][0]) / 2, (px[i - 1][1] + px[i][1]) / 2
            painter.drawText(QPointF(mx + r * 2, my - r * 2), txt)
        if len(pts) >= 3:                           # polyline: running total at the last point
            painter.drawText(QPointF(px[-1][0] + r * 2, px[-1][1] + r * 6), f"Σ {total:.2f} m")
        painter.restore()

    # ── Measure tool (public) ────────────────────────────────────────

    def set_measure_multi(self, on: bool):
        """True: every click adds a point (polyline with a running total). False: two points, then restart."""
        self._measure_multi = bool(on)
        self._measure_pts = []
        self.update()

    def clear_measure(self):
        self._measure_pts = []
        self.update()

    def measure_total(self) -> float:
        p = self._measure_pts
        return sum(math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]) for i in range(1, len(p)))

    # ── Manual map editing (4.9.0) ───────────────────────────────────

    def is_editing(self) -> bool:
        return self._editor is not None

    def begin_edit(self) -> bool:
        """Start editing the grid that is shown. Vector walls are dropped (they would hide the edits)."""
        if self._grid is None or self._grid.size == 0:
            return False
        if self._segments:
            self._segments = []
            self._render_grid()
        self._editor = MapEditor(self._grid, self._resolution)
        self.set_mode(MODE_EDIT)
        self.setFocus()
        self._emit_edit_state()
        self.update()
        return True

    def end_edit(self):
        if self._editor is None:
            return
        self._edit_stroking = False
        self._editor.end()
        self._editor = None
        self.set_mode(MODE_GOAL)
        self._render_grid()
        self.update()

    def _abort_edit(self):
        """The grid array was replaced from outside (SLAM, clean map, load): stop editing quietly."""
        if self._editor is not None:
            self._editor = None
            self._edit_stroking = False
            self._edit_drag = None
            if self._mode == MODE_EDIT:
                self._mode = MODE_GOAL
                self.setCursor(Qt.CursorShape.ArrowCursor)
            self.edit_ended.emit()

    def set_edit_tool(self, tool: str):
        if tool in EDIT_TOOLS:
            self._edit_tool = tool
            self._edit_drag = None
            self.update()

    def set_edit_brush_m(self, metres: float):
        self._edit_brush_m = max(0.02, float(metres))
        self.update()

    def set_edit_snap(self, on: bool):
        self._edit_snap = bool(on)

    def edit_undo(self):
        if self._editor is not None and self._editor.undo():
            self._render_grid(); self._emit_edit_state(); self.update()

    def edit_redo(self):
        if self._editor is not None and self._editor.redo():
            self._render_grid(); self._emit_edit_state(); self.update()

    def edit_thicken(self, cells: int) -> int:
        n = self._editor.thicken(cells) if self._editor is not None else 0
        self._render_grid(); self._emit_edit_state(); self.update()
        return n

    def edit_thin(self, cells: int) -> int:
        n = self._editor.thin(cells) if self._editor is not None else 0
        self._render_grid(); self._emit_edit_state(); self.update()
        return n

    def edit_clear_specks(self, min_cells: int = 4) -> int:
        n = self._editor.clear_small_blobs(min_cells) if self._editor is not None else 0
        self._render_grid(); self._emit_edit_state(); self.update()
        return n

    def has_edits(self) -> bool:
        return self._editor is not None and self._editor.can_undo

    def _emit_edit_state(self):
        ed = self._editor
        self.edit_state_changed.emit(bool(ed and ed.can_undo), bool(ed and ed.can_redo))

    def _do_render(self):
        if self._grid is not None:
            self._render_grid()
            self.update()

    def _world_to_cell(self, wx: float, wy: float) -> tuple[float, float]:
        return (wx - self._origin_x) / self._resolution, (wy - self._origin_y) / self._resolution

    def _cell_to_world(self, u: float, v: float) -> tuple[float, float]:
        return self._origin_x + u * self._resolution, self._origin_y + v * self._resolution

    def _brush_cells(self) -> float:
        return max(1.0, self._edit_brush_m / self._resolution)

    def _edit_press(self, wx: float, wy: float):
        u, v = self._world_to_cell(wx, wy)
        self._edit_cur = (u, v)
        if self._edit_tool in _EDIT_VALUE:               # freehand brush
            self._editor.begin()
            self._edit_stroking = True
            self._editor.line(u, v, u, v, self._brush_cells(), _EDIT_VALUE[self._edit_tool])
            self._edit_last = (u, v)
            if not self._render_timer.isActive():
                self._render_timer.start(30)
        else:                                            # line / rectangle: preview until release
            self._edit_drag = (u, v)
        self.update()

    def _edit_move(self, wx: float, wy: float):
        u, v = self._world_to_cell(wx, wy)
        if self._edit_stroking and self._edit_last is not None:
            self._editor.line(self._edit_last[0], self._edit_last[1], u, v, self._brush_cells(),
                              _EDIT_VALUE[self._edit_tool])
            self._edit_last = (u, v)
            if not self._render_timer.isActive():
                self._render_timer.start(30)
        elif self._edit_drag is not None and self._edit_tool == "line" and self._edit_snap:
            u, v = snap_angle(self._edit_drag[0], self._edit_drag[1], u, v, 45.0)
        self._edit_cur = (u, v)

    def _edit_release(self):
        ed = self._editor
        if self._edit_stroking:
            self._edit_stroking = False
            ed.end()
        elif self._edit_drag is not None and self._edit_cur is not None:
            (u0, v0), (u1, v1) = self._edit_drag, self._edit_cur
            ed.begin()
            if self._edit_tool == "line":
                ed.line(u0, v0, u1, v1, self._brush_cells(), WALL)
            elif self._edit_tool == "rect_clear":
                ed.rect(u0, v0, u1, v1, FREE)
            elif self._edit_tool == "rect_wall":
                ed.rect(u0, v0, u1, v1, WALL)
            ed.end()
        self._edit_drag = None
        self._render_timer.stop()
        self._render_grid()
        self._emit_edit_state()
        self.update()

    def _draw_edit_overlay(self, painter: QPainter, bs: float):
        if self._mode != MODE_EDIT or self._editor is None or self._edit_cur is None:
            return
        tool = self._edit_tool
        col = _EDIT_COLOR.get(tool, qn(255, 255, 255))
        cells = self._brush_cells()

        def px(u, v):
            return self._w2px(*self._cell_to_world(u, v))

        painter.save()
        u, v = self._edit_cur
        if tool in ("wall", "erase", "unknown") or (tool == "line" and self._edit_drag is None):
            cx, cy = px(u, v)
            r = cells / 2.0 * bs
            painter.setPen(QPen(col, max(1.0, 1.5 / self._zoom)))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawEllipse(QPointF(cx, cy), r, r)
        elif tool == "line" and self._edit_drag is not None:
            p0, p1 = px(*self._edit_drag), px(u, v)
            wide = QPen(QColor(col.red(), col.green(), col.blue(), 110), cells * bs)
            wide.setCapStyle(Qt.PenCapStyle.RoundCap)
            painter.setPen(wide)
            painter.drawLine(QPointF(*p0), QPointF(*p1))
            painter.setPen(QPen(col, max(1.0, 1.5 / self._zoom)))
            painter.drawLine(QPointF(*p0), QPointF(*p1))
        elif tool in ("rect_clear", "rect_wall") and self._edit_drag is not None:
            p0, p1 = px(*self._edit_drag), px(u, v)
            painter.setPen(QPen(col, max(1.0, 1.5 / self._zoom), Qt.PenStyle.DashLine))
            painter.setBrush(QBrush(QColor(col.red(), col.green(), col.blue(), 60)))
            painter.drawRect(QRectF(min(p0[0], p1[0]), min(p0[1], p1[1]), abs(p0[0] - p1[0]), abs(p0[1] - p1[1])))
        painter.restore()

    def _draw_cursor_readout(self, painter: QPainter):
        """x / y of the mouse in metres (and the cell state) while editing or measuring."""
        if self._mode not in (MODE_EDIT, MODE_MEASURE) or self._cursor_world is None or self._grid is None:
            return
        wx, wy = self._cursor_world
        u, v = self._world_to_cell(wx, wy)
        r, c = int(math.floor(v)), int(math.floor(u))
        h, w = self._grid.shape
        state = "—"
        if 0 <= r < h and 0 <= c < w:
            val = int(self._grid[r, c])
            state = "■" if val > 50 else ("□" if val == 0 else "?")
        text = f"x {wx:6.2f}  y {wy:6.2f} m   {state}"
        painter.save()
        f = QFont(); f.setPixelSize(12); f.setBold(True); painter.setFont(f)
        tw = painter.fontMetrics().horizontalAdvance(text) + 16
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(qn(13, 17, 23, 215)))
        painter.drawRoundedRect(QRectF(10, 10, tw, 24), 6, 6)
        painter.setPen(qn(230, 237, 243))
        painter.drawText(QRectF(10, 10, tw, 24), Qt.AlignmentFlag.AlignCenter, text)
        painter.restore()

    def _draw_scale_bar(self, painter: QPainter, bs: float):
        if self._map_w <= 0:
            return
        px_per_m = bs / self._resolution * self._zoom
        meters = 1.0
        for cand in (0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50):
            meters = cand
            if px_per_m * cand >= 70:
                break
        length = px_per_m * meters
        x0, y0 = self.width() - length - 58, self.height() - 22
        painter.save()
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(qn(0, 0, 0, 130))
        painter.drawRoundedRect(QRectF(x0 - 8, y0 - 18, length + 16 + 38, 30), 6, 6)
        pen = QPen(qn(255, 255, 255, 230), 2)
        painter.setPen(pen)
        painter.drawLine(QLineF(x0, y0, x0 + length, y0))
        painter.drawLine(QLineF(x0, y0 - 5, x0, y0 + 5))
        painter.drawLine(QLineF(x0 + length, y0 - 5, x0 + length, y0 + 5))
        f = QFont()
        f.setPixelSize(12)
        painter.setFont(f)
        label = f"{meters:g} m"
        painter.drawText(QPointF(x0 + length + 8, y0 + 4), label)
        painter.restore()

    def _draw_minimap(self, painter: QPainter):
        if self._pixmap is None or self._zoom < 1.6:
            return
        mw = 150
        mh = max(40, int(mw * self._map_h / max(1, self._map_w)))
        mh = min(mh, 150)
        x0, y0 = self.width() - mw - 12, 12
        painter.save()
        painter.setOpacity(0.92)
        painter.fillRect(x0 - 3, y0 - 3, mw + 6, mh + 6, qn(13, 17, 23, 220))
        painter.drawPixmap(x0, y0, mw, mh, self._pixmap)
        bs = self._base_scale() * self._zoom
        # visible rectangle in map-pixel coordinates
        vx0 = -self._pan_x / bs
        vy0 = -self._pan_y / bs
        vx1 = (self.width() - self._pan_x) / bs
        vy1 = (self.height() - self._pan_y) / bs
        sx, sy = mw / self._map_w, mh / self._map_h
        painter.setPen(QPen(qn(88, 166, 255), 1.5))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(QRectF(x0 + max(0, vx0) * sx, y0 + max(0, vy0) * sy,
                                (min(self._map_w, vx1) - max(0, vx0)) * sx,
                                (min(self._map_h, vy1) - max(0, vy0)) * sy))
        rx, ry = self._w2px(self.robot_x, self.robot_y)
        b0 = self._base_scale()
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QBrush(qn(248, 81, 73)))
        painter.drawEllipse(QPointF(x0 + rx / b0 * sx, y0 + ry / b0 * sy), 3, 3)
        painter.restore()

    def _draw_scan(self, painter: QPainter):
        if not self._scan_pts:
            return
        painter.save()
        pen = QPen(C_SCAN, max(1.5, 2 / self._zoom))
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(pen)
        dot_r = max(1, 2 / self._zoom)
        for sx, sy in self._scan_pts:
            px, py = self._w2px(sx, sy)
            painter.drawEllipse(QPointF(px, py), dot_r, dot_r)
        painter.restore()

    def _draw_nav_path(self, painter: QPainter):
        """
        Vẽ đường Nav2 path giữa các waypoints.
        FIX 5: thêm painter.save/restore để tránh ảnh hưởng painter
                state sang các hàm vẽ phía sau.
        """
        if len(self._nav_path) < 2:
            return

        painter.save()   # FIX 5

        # Đường liền màu xanh lá mờ
        pen = QPen(C_NAV_PATH, max(2, 3 / self._zoom))
        pen.setStyle(Qt.PenStyle.SolidLine)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)

        # FIX 1: QPainterPath đã được import ở đầu file
        path = QPainterPath()
        x0, y0 = self._w2px(*self._nav_path[0])
        path.moveTo(x0, y0)
        for wx, wy in self._nav_path[1:]:
            px, py = self._w2px(wx, wy)
            path.lineTo(px, py)
        painter.drawPath(path)

        # Chấm nhỏ tại mỗi điểm (mỗi 5 điểm 1 chấm để không quá dày)
        dot_r = max(1.5, 2.5 / self._zoom)
        painter.setBrush(QBrush(qn(63, 185, 80, 120)))
        painter.setPen(Qt.PenStyle.NoPen)
        for wx, wy in self._nav_path[::5]:
            px, py = self._w2px(wx, wy)
            painter.drawEllipse(QPointF(px, py), dot_r, dot_r)

        painter.restore()  # FIX 5

    # 4.16 — vẽ lộ trình bằng bộ vẽ dùng chung (route_style) để Navigation / Routes / Fleet giống nhau
    def _draw_waypoints(self, painter: QPainter):
        if not self._waypoints:
            return
        items = RS.to_items(self._waypoints)
        k = 1.0 / max(self._zoom, 1e-6)
        painter.save()
        RS.draw_route(painter, items, lambda x, y: self._w2px(x, y), k,
                      overlay=self._wp_overlay, selected=self._wp_selected,
                      status=self._wp_status)
        painter.restore()

    def _draw_pose_estimate(self, painter: QPainter):
        if self._pose_est is None:
            return

        painter.save()
        ex, ey, eyaw = self._pose_est
        epx, epy = self._w2px(ex, ey)

        r_unc = max(20, int(28 / self._zoom))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.setPen(QPen(qn(50, 220, 120, 80),
                            max(1, 1.5 / self._zoom),
                            Qt.PenStyle.DashLine))
        painter.drawEllipse(QPointF(epx, epy), r_unc, r_unc)

        r_dot = max(5, int(7 / self._zoom))
        painter.setBrush(QBrush(C_POSE_EST))
        painter.setPen(QPen(qn(0, 0, 0, 160), max(1, 1.5 / self._zoom)))
        painter.drawEllipse(QPointF(epx, epy), r_dot, r_dot)

        arrow_len = r_unc + max(12, int(18 / self._zoom))
        ax = epx + arrow_len * math.cos(eyaw)
        ay = epy - arrow_len * math.sin(eyaw)

        pen_arrow = QPen(C_POSE_EST, max(3, int(4 / self._zoom)))
        pen_arrow.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(pen_arrow)
        painter.drawLine(QPointF(epx, epy), QPointF(ax, ay))
        painter.restore()

    def _draw_robot(self, painter: QPainter, bs: float):
        rx, ry = self._w2px(self.robot_x, self.robot_y)
        ppm    = bs / self._resolution
        rl     = self._robot_len * ppm
        rw     = self._robot_wid * ppm
        cxo    = self._robot_cx * ppm

        painter.save()
        painter.translate(rx, ry)
        painter.rotate(-math.degrees(self.robot_yaw))

        # ── Thân chính — bo góc ──────────────────────────────────────
        # FIX 2: QRectF đã import ở đầu file, không cần import inline
        if self._safety:
            from agv_hmi.core import robot_profile as _RP
            for kind, col in (("slow", qn(240, 136, 62)), ("stop", qn(248, 81, 73))):
                x0, x1, y0, y1 = _RP.zone_rect(self._safety, kind)
                painter.setPen(QPen(col, max(1.0, 1.5 / self._zoom), Qt.PenStyle.DashLine))
                fill = QColor(col); fill.setAlpha(30)
                painter.setBrush(QBrush(fill))
                # painter y points to the robot's right: base-frame y (left +) is flipped
                painter.drawRect(QRectF(x0 * ppm, -y1 * ppm, (x1 - x0) * ppm, (y1 - y0) * ppm))
        body = QRectF(cxo - rl / 2, -rw / 2, rl, rw)
        painter.setBrush(QBrush(qn(55, 138, 221, 210)))
        painter.setPen(QPen(qn(255, 255, 255, 200),
                            max(1, 1.5 / self._zoom)))
        painter.drawRoundedRect(body, rw * 0.18, rw * 0.18)

        # ── 4 bánh xe ────────────────────────────────────────────────
        wheel_w     = max(2, rw * 0.18)
        wheel_h     = max(3, rl * 0.22)
        wheel_color = qn(30, 30, 40, 220)
        painter.setBrush(QBrush(wheel_color))
        painter.setPen(Qt.PenStyle.NoPen)
        for wx_off, wy_off in [
            (cxo + rl * 0.30,  rw * 0.50),
            (cxo + rl * 0.30, -rw * 0.50),
            (cxo - rl * 0.30,  rw * 0.50),
            (cxo - rl * 0.30, -rw * 0.50),
        ]:
            painter.drawRoundedRect(
                QRectF(wx_off - wheel_h / 2,
                       wy_off - wheel_w / 2,
                       wheel_h, wheel_w),
                2, 2,
            )

        # ── Mũi tên hướng ────────────────────────────────────────────
        arrow_len = int(cxo + rl / 2 + max(8, 12 / self._zoom))
        pen_arrow = QPen(qn(248, 81, 73), max(2, 3 / self._zoom))
        pen_arrow.setCapStyle(Qt.PenCapStyle.RoundCap)
        painter.setPen(pen_arrow)
        painter.drawLine(QPointF(0, 0), QPointF(arrow_len, 0))

        head = max(4, int(6 / self._zoom))
        tip  = arrow_len
        pts  = [QPoint(tip, 0),
                QPoint(tip - head, -head // 2),
                QPoint(tip - head,  head // 2)]
        painter.setBrush(QBrush(qn(248, 81, 73)))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawPolygon(QPolygon(pts))

        painter.restore()

    def _draw_off_banner(self, painter: QPainter):
        fnt = QFont(); fnt.setPixelSize(14); painter.setFont(fnt)
        t = T("Xe đang ở bản đồ khác nên không hiện trên bản đồ này")
        r = QRectF(12, 12, painter.fontMetrics().horizontalAdvance(t) + 24, 34)
        painter.setPen(Qt.PenStyle.NoPen); painter.setBrush(qn(40, 20, 0, 215)); painter.drawRoundedRect(r, 6, 6)
        painter.setPen(QPen(C_POSE_EST)); painter.drawText(r, Qt.AlignmentFlag.AlignCenter, t)

    def _draw_pose_mode_banner(self, painter: QPainter):
        banner_h = 32
        painter.fillRect(0, 0, self.width(), banner_h, qn(40, 20, 0, 200))
        painter.setPen(QPen(C_POSE_EST, 2))
        painter.drawLine(0, banner_h - 1, self.width(), banner_h - 1)

        fnt = QFont()
        fnt.setPixelSize(13)
        fnt.setWeight(QFont.Weight.Medium)
        painter.setFont(fnt)
        painter.setPen(QPen(C_POSE_EST))
        painter.drawText(
            0, 0, self.width(), banner_h,
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
            T("  ✛  Chế độ 2D Pose Estimate — Click vị trí robot, kéo để set hướng"),
        )

    # ── Coordinate helpers ──────────────────────────────────────────

    def _base_scale(self) -> float:
        if self._map_w <= 0 or self._map_h <= 0:
            return 1.0
        return min(
            self.width()  / self._map_w,
            self.height() / self._map_h,
        )

    def _reset_view(self):
        if self._map_w <= 0 or self._map_h <= 0:
            return
        s = self._base_scale()
        self._zoom  = 1.0
        self._pan_x = (self.width()  - self._map_w * s) / 2
        self._pan_y = (self.height() - self._map_h * s) / 2

    def _w2px(self, wx: float, wy: float) -> tuple[float, float]:
        bs = self._base_scale()
        px = (wx - self._origin_x) / self._resolution * bs
        py = (self._map_h - (wy - self._origin_y) / self._resolution) * bs
        return px, py

    def _widget_to_world(self, sx: float, sy: float) -> tuple[float, float]:
        s = self._base_scale() * self._zoom
        if s <= 0:
            return 0.0, 0.0
        mx = (sx - self._pan_x) / s
        my = (sy - self._pan_y) / s
        wx = mx * self._resolution + self._origin_x
        wy = (self._map_h - my) * self._resolution + self._origin_y
        return wx, wy