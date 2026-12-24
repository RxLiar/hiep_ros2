"""Map widget for drawing multiple AGVs + TBD AMRA factory lane graph (waypoints, intersections,
delivery/conveyor stations, chargers, passing bays, doors & fixed routes A->B)."""
from __future__ import annotations

import heapq
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PyQt6.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap, QPolygonF
from PyQt6.QtWidgets import QWidget

from agv_hmi.ui import route_style as RS
from agv_hmi.ui import nav_i18n  # noqa: F401  (chuỗi navp_type_*)
from agv_hmi.ui.i18n import tr
from agv_hmi.ui.v5.theme import qc, qn  # noqa: F401
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc

NODE_COLORS = {
    "waypoint": qc("#388BFD"),
    "intersection": qc("#58A6FF"),
    "station": qc("#2EA043"),
    "conveyor": qc("#3FB950"),
    "charger": qc("#D29922"),
    "passing_bay": qc("#A371F7"),
    "door": qc("#A371F7"),
    "elevator": qc("#A371F7"),
}


def _norm_node(n: dict) -> dict:
    nid = str(n.get("node_id") or n.get("id") or "")
    kind = str(n.get("node_type") or n.get("kind") or "waypoint").lower()
    return {
        "id": nid,
        "x": float(n.get("x", 0.0)),
        "y": float(n.get("y", 0.0)),
        "kind": kind,
        "label": str(n.get("label") or nid),
        "zone": str(n.get("zone") or ""),
        "exclusive_group": str(n.get("exclusive_group") or ""),
    }


def _norm_edge(e) -> dict:
    if isinstance(e, (list, tuple)) and len(e) >= 2:
        return {"u": str(e[0]), "v": str(e[1]), "bidirectional": True, "speed_limit": 0.8, "forbidden": False}
    return {
        "edge_id": str(e.get("edge_id") or ""),
        "u": str(e.get("src") or e.get("u") or ""),
        "v": str(e.get("dst") or e.get("v") or ""),
        "bidirectional": bool(e.get("bidirectional", True)),
        "speed_limit": float(e.get("max_speed_mps", e.get("speed_limit", 0.8))),
        "forbidden": bool(e.get("forbidden", False)),
    }


class FleetMapWidget(QWidget):
    robot_selected = pyqtSignal(str)
    node_selected = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(460, 340)
        self.setMouseTracking(True)
        self._map_id = ""
        self._robots: list[dict] = []
        self._selected_robot_id = ""
        self._pixmap: QPixmap | None = None
        self._origin_x = 0.0
        self._origin_y = 0.0
        self._resolution = 0.05
        self._map_w = 0
        self._map_h = 0
        self._gray = None                      # 5.1.2: ảnh map (0 tường … 255 trống) để kiểm làn có khớp map không

        self._runtime_origin_x: float | None = None
        self._runtime_origin_y: float | None = None
        self._runtime_resolution: float | None = None
        self._runtime_map_w = 0
        self._runtime_map_h = 0
        self._runtime_frame_id = ""
        self._last_coordinate_source = "yaml"

        # Đồ thị làn ảo nhà máy (đồng bộ 1:1 với ACS factory_map.json)
        self._graph_nodes: list[dict] = []
        self._graph_edges: list[dict] = []
        self._fixed_routes: list[dict] = []
        self._highlight_route: list[str] = []
        self._node_locks: dict[str, str] = {}
        self._show_graph_overlay = True
        self._graph_source = ""
        self._route_overlay = True            # 4.16: vẽ lộ trình đang chạy của từng robot

        self._robot_screen_positions: dict[str, QPointF] = {}
        self._node_screen_positions: dict[str, QPointF] = {}
        self._outside_warned: set[tuple[str, str]] = set()

        self.load_factory_graph()

    # ------------------------------------------------------------------
    # Factory lane graph (waypoints, intersections, stations, chargers)
    # ------------------------------------------------------------------
    def load_factory_graph(self, json_path: str | None = None) -> bool:
        """4.26.1: chỉ nạp file người dùng CHỌN (hoặc ~/.agv_hmi/factory_map.json).
        Không còn tự nạp factory_map.json MẪU trong repo ACS (toạ độ mẫu không khớp map thật -> vẽ sai chỗ).
        Trả False và ghi lý do vào ``last_graph_error`` khi file không có nút nào."""
        self.last_graph_error = ""
        cands = [Path(json_path).expanduser()] if json_path else [Path.home() / ".agv_hmi" / "factory_map.json"]
        for cand in cands:
            if not cand.is_file():
                continue
            try:
                data = json.loads(cand.read_text(encoding="utf-8"))
            except (OSError, ValueError) as exc:
                self.last_graph_error = T("Không đọc được JSON: {}", exc)
                continue
            if self._graph_parts(data)[0]:          # chỉ thay đồ thị đang vẽ khi file mới hợp lệ
                if self.set_factory_graph(data, source=str(cand)):
                    return True
            self.last_graph_error = T("File không có nút nào theo định dạng đồ thị (nodes/edges).")
        if not json_path:
            self.set_factory_graph({}, source="")
        return False

    @staticmethod
    def _graph_parts(data) -> tuple[list, list, dict]:
        """Nhận cả 3 kiểu: factory_map.json (nodes/edges là DANH SÁCH), đồ thị ACS 4.19+ (nodes/edges là DICT theo
        mã), và gói {"graph": {...}} / {"published": {...}}."""
        if not isinstance(data, dict):
            return [], [], {}
        for k in ("graph", "published"):
            if isinstance(data.get(k), dict) and "nodes" in data[k]:
                inner = dict(data[k])
                inner.setdefault("map_id", data.get("map_id", ""))
                data = inner
                break

        def as_list(v, key):
            if isinstance(v, dict):
                return [dict(x, **{key: x.get(key) or k}) if isinstance(x, dict) else x for k, x in v.items()]
            return list(v or [])
        return as_list(data.get("nodes"), "node_id"), as_list(data.get("edges"), "edge_id"), data

    def set_factory_graph(self, data: dict, source: str = "custom") -> int:
        nodes, edges, d = self._graph_parts(data)
        self._graph_nodes = [_norm_node(n) for n in nodes if isinstance(n, dict) and (n.get("node_id") or n.get("id"))]
        self._graph_edges = [_norm_edge(e) for e in edges if isinstance(e, (dict, list, tuple))]
        self._fixed_routes = list(d.get("fixed_routes") or [])
        self._graph_source = source
        self.graph_map_id = str(d.get("map_id") or "")
        self.update()
        return len(self._graph_nodes)

    def use_acs_graph_for(self, map_id: str) -> int:
        """4.26.1: đồ thị chung ACS của map này (HMI nhận qua MQTT từ 4.19, ~/.agv_hmi/acs_graph) — tự hiện, không cần
        nạp JSON. Không ghi đè đồ thị người dùng vừa chọn bằng tay."""
        if self._graph_source and not self._graph_source.startswith("acs:"):
            return len(self._graph_nodes)
        try:
            from agv_hmi.core import acs_graph as AG
            g = AG.load_map(map_id, AG.GRAPH_DIR) if map_id else {"nodes": [], "edges": []}
        except Exception:
            g = {"nodes": [], "edges": []}
        return self.set_factory_graph({**g, "map_id": map_id}, source=f"acs:{map_id}" if g.get("nodes") else "")

    def graph_mismatch(self) -> dict:
        """5.1.2: đồ thị đang vẽ có thuộc map đang xem không. {} = khớp hoặc chưa đủ dữ liệu để biết.
        other: mã map ghi trong tệp khác map đang xem; walls: số làn đi xuyên tường; out: số nút nằm ngoài vùng trống."""
        if not self._graph_nodes or self._pixmap is None or self._pixmap.isNull() or self._gray is None:
            return {}
        other = self.graph_map_id if self.graph_map_id and self._map_id and self.graph_map_id != self._map_id else ""
        ox, oy, res, w, h, _ = self._coordinate_map_info()

        def cell(x, y):
            c, r = int((x - ox) / res), int(h - (y - oy) / res)
            return int(self._gray[r, c]) if 0 <= r < h and 0 <= c < w else -1
        n_map = {n["id"]: n for n in self._graph_nodes}
        out = sum(1 for n in self._graph_nodes if cell(n["x"], n["y"]) < 230)
        walls = 0
        for e in self._graph_edges:
            a, b = n_map.get(e["u"]), n_map.get(e["v"])
            if a is None or b is None or e["forbidden"]:
                continue
            k = max(2, int(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / res))
            walls += any(0 <= cell(a["x"] + (b["x"] - a["x"]) * i / k, a["y"] + (b["y"] - a["y"]) * i / k) < 90 for i in range(k + 1))
        return {"other": other, "walls": walls, "out": out} if other or walls or out else {}

    def refresh_acs_graph(self) -> None:
        """5.1.2: ACS phát hành bản làn mới cho map đang xem thì vẽ lại, không phải chọn lại map."""
        if not self._map_id or self.user_graph():
            return
        try:
            from agv_hmi.core import acs_graph as AG
            t = (Path(AG.GRAPH_DIR) / "maps" / f"{self._map_id}.json").stat().st_mtime
        except OSError:
            t = 0.0
        if (self._map_id, t) != getattr(self, "_acs_seen", None):
            self._acs_seen = (self._map_id, t); self.use_acs_graph_for(self._map_id)

    def graph_key(self) -> tuple:
        return (self._graph_source, len(self._graph_nodes), self._map_id, getattr(self, "_acs_seen", None), self._gray is not None)

    def user_graph(self) -> bool:
        """Đồ thị do người dùng nạp từ tệp (không phải bản ACS gửi xuống)."""
        return bool(self._graph_nodes) and not self._graph_source.startswith("acs:")

    def drop_user_graph(self) -> None:
        self._graph_source = ""; self._highlight_route = []; self.use_acs_graph_for(self._map_id)

    def set_show_graph_overlay(self, visible: bool) -> None:
        self._show_graph_overlay = bool(visible)
        self.update()

    def set_highlight_route(self, node_ids: list[str]) -> None:
        self._highlight_route = list(node_ids or [])
        self.update()

    def set_node_locks(self, locks: dict[str, str]) -> None:
        self._node_locks = dict(locks or {})
        self.update()

    def has_graph(self) -> bool:
        return bool(self._graph_nodes)

    def set_show_robot_routes(self, on: bool) -> None:
        self._route_overlay = bool(on)
        self.update()

    def robot_routes(self) -> list[tuple[dict, list[dict]]]:
        """[(robot, items)] cho robot có route_path (items dạng route_style)."""
        out = []
        for r in self._robots:
            path = r.get("route_path")
            if isinstance(path, (list, tuple)) and len(path) >= 1:
                items = RS.to_items(path)
                if items:
                    out.append((r, items))
        return out

    def get_graph_nodes(self) -> list[dict]:
        return list(self._graph_nodes)

    def get_fixed_routes(self) -> list[dict]:
        return list(self._fixed_routes)

    def shortest_path(self, start_id: str, goal_id: str) -> list[str]:
        n_map = {n["id"]: n for n in self._graph_nodes}
        if start_id not in n_map or goal_id not in n_map:
            return []
        if start_id == goal_id:
            return [start_id]
        adj: dict[str, list[tuple[str, float]]] = {nid: [] for nid in n_map}
        for e in self._graph_edges:
            if e["forbidden"] or e["u"] not in n_map or e["v"] not in n_map:
                continue
            a, b = n_map[e["u"]], n_map[e["v"]]
            w = math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / max(0.1, e["speed_limit"])
            adj[e["u"]].append((e["v"], w))
            if e["bidirectional"]:
                adj[e["v"]].append((e["u"], w))
        pq: list[tuple[float, str]] = [(0.0, start_id)]
        best = {start_id: 0.0}
        prev: dict[str, str | None] = {start_id: None}
        while pq:
            d, u = heapq.heappop(pq)
            if u == goal_id:
                out, cur = [], goal_id
                while cur is not None:
                    out.append(cur)
                    cur = prev[cur]
                return list(reversed(out))
            if d > best.get(u, float("inf")):
                continue
            for v, w in adj.get(u, []):
                nd = d + w
                if nd < best.get(v, float("inf")):
                    best[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        return []

    def path_distance_m(self, node_ids: list[str]) -> float:
        n_map = {n["id"]: n for n in self._graph_nodes}
        total = 0.0
        for i in range(len(node_ids) - 1):
            a, b = n_map.get(node_ids[i]), n_map.get(node_ids[i + 1])
            if a and b:
                total += math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        return total

    # ------------------------------------------------------------------
    # Existing FleetMapWidget public API (preserved 100%)
    # ------------------------------------------------------------------
    def set_map_id(self, map_id: str) -> None:
        map_id = str(map_id or "").strip()
        if map_id == self._map_id and self._pixmap is not None and not self._pixmap.isNull():
            return
        self._map_id = map_id
        self._load_registered_map(map_id)
        self.use_acs_graph_for(map_id)                                   # 4.26.1
        self.update()

    def map_image_missing(self) -> bool:
        return bool(self._map_id) and (self._pixmap is None or self._pixmap.isNull())

    def reload_current_map(self) -> None:
        self._load_registered_map(self._map_id)
        self.update()

    def set_robots(self, robots: list[dict]) -> None:
        self._robots = list(robots or [])
        self.update()

    def set_selected_robot(self, robot_id: str) -> None:
        self._selected_robot_id = str(robot_id or "")
        self.update()

    def set_runtime_map_info(self, msg) -> None:
        try:
            info = msg.info
            width = int(info.width)
            height = int(info.height)
            resolution = float(info.resolution)
            origin_x = float(info.origin.position.x)
            origin_y = float(info.origin.position.y)
            if width <= 0 or height <= 0 or resolution <= 0.0:
                return
            self._runtime_origin_x = origin_x
            self._runtime_origin_y = origin_y
            self._runtime_resolution = resolution
            self._runtime_map_w = width
            self._runtime_map_h = height
            self._runtime_frame_id = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            self._outside_warned.clear()
            self.update()
        except Exception as exc:
            print(f"[FleetMapWidget] Cannot read runtime /map info: {exc}")

    def _runtime_matches_loaded_map(self) -> bool:
        if (
            self._runtime_origin_x is None
            or self._runtime_origin_y is None
            or self._runtime_resolution is None
            or self._runtime_map_w <= 0
            or self._runtime_map_h <= 0
            or self._map_w <= 0
            or self._map_h <= 0
        ):
            return False
        return (
            self._runtime_map_w == self._map_w
            and self._runtime_map_h == self._map_h
            and math.isclose(float(self._runtime_resolution), float(self._resolution), rel_tol=1e-6, abs_tol=1e-9)
        )

    def _coordinate_map_info(self) -> tuple[float, float, float, int, int, str]:
        if self._runtime_matches_loaded_map():
            self._last_coordinate_source = "runtime /map"
            return (
                float(self._runtime_origin_x), float(self._runtime_origin_y),
                float(self._runtime_resolution), int(self._runtime_map_w),
                int(self._runtime_map_h), self._last_coordinate_source,
            )
        self._last_coordinate_source = "active.yaml"
        return (
            float(self._origin_x), float(self._origin_y),
            float(self._resolution), int(self._map_w),
            int(self._map_h), self._last_coordinate_source,
        )

    def load_map_file(self, yaml_path: str) -> bool:
        try:
            path = Path(yaml_path).expanduser()
            meta = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            image_path = Path(str(meta.get("image", "")))
            if not image_path.is_absolute():
                image_path = path.parent / image_path
            raw = QImage(str(image_path)).convertToFormat(QImage.Format.Format_Grayscale8)
            if raw.isNull():
                return False
            self._resolution = float(meta.get("resolution", 0.05))
            origin = meta.get("origin", [0.0, 0.0, 0.0])
            self._origin_x = float(origin[0])
            self._origin_y = float(origin[1])
            self._map_w = raw.width()
            self._map_h = raw.height()

            ptr = raw.constBits()
            ptr.setsize(raw.sizeInBytes())
            arr = np.frombuffer(ptr, dtype=np.uint8).reshape((self._map_h, raw.bytesPerLine()))[:, : self._map_w].copy()
            if int(meta.get("negate", 0)):
                arr = 255 - arr
            rgb = np.ascontiguousarray(np.stack([arr, arr, arr], axis=2))
            qimg = QImage(rgb.data, self._map_w, self._map_h, self._map_w * 3, QImage.Format.Format_RGB888).copy()
            self._pixmap = QPixmap.fromImage(qimg); self._gray = arr
            self._outside_warned.clear()
            self.update()
            return True
        except Exception as exc:
            print(f"[FleetMapWidget] Cannot load map '{yaml_path}': {exc}")
            self._pixmap = None
            self._map_w = 0
            self._map_h = 0
            return False

    def _load_registered_map(self, map_id: str) -> None:
        self._pixmap = None
        if not map_id:
            return
        base = Path.home() / ".agv_hmi" / "fleet_maps" / map_id
        for candidate in (base / "active.yaml", base / f"{map_id}.yaml", Path.home() / "maps" / f"{map_id}.yaml"):
            if candidate.exists() and self.load_map_file(str(candidate)):
                return

    # ------------------------------------------------------------------
    # Painting
    # ------------------------------------------------------------------
    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        if not painter.isActive():
            return
        try:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            painter.fillRect(self.rect(), qc("#0D1117"))
            self._robot_screen_positions.clear()
            self._node_screen_positions.clear()

            if self._pixmap is not None and not self._pixmap.isNull():
                target_rect = self._map_target_rect()
                source_rect = QRectF(0.0, 0.0, float(self._pixmap.width()), float(self._pixmap.height()))
                painter.drawPixmap(target_rect, self._pixmap, source_rect)
                to_screen = lambda x, y, rid="": self._world_to_map_screen(x, y, target_rect, rid)  # noqa: E731
            else:
                self._draw_grid(painter)
                to_screen = self._make_auto_fit_projector()

            if self._show_graph_overlay and self._graph_nodes:
                self._draw_factory_graph(painter, to_screen)

            if self._route_overlay:
                self._draw_robot_routes(painter, to_screen)

            for robot in self._robots:
                pos = to_screen(float(robot.get("x", 0.0)), float(robot.get("y", 0.0)), str(robot.get("robot_id", "")))
                self._draw_robot(painter, robot, pos)

            self._draw_header_and_legend(painter)
        except Exception as exc:
            print(f"[FleetMapWidget] paint error: {exc}")
            painter.resetTransform()
            painter.fillRect(self.rect(), qc("#0D1117"))
            painter.setPen(qc("#F85149"))
            painter.drawText(self.rect(), Qt.AlignmentFlag.AlignCenter, f"Fleet map paint error\n{exc}")
        finally:
            painter.end()

    _ROUTE_PALETTE = [qc("#58A6FF"), qc("#F78166"), qc("#56D364"), qc("#D2A8FF"),
                      qc("#FFA657"), qc("#79C0FF")]

    def route_color(self, robot_id: str) -> QColor:
        ids = sorted(str(r.get("robot_id", "")) for r in self._robots)
        i = ids.index(robot_id) if robot_id in ids else 0
        return self._ROUTE_PALETTE[i % len(self._ROUTE_PALETTE)]

    def _draw_robot_routes(self, painter: QPainter, to_screen) -> None:
        """Lộ trình đang chạy của từng robot, cùng ký hiệu với Navigation/Routes. Robot đang chọn: đầy đủ tên + khoảng cách."""
        routes = self.robot_routes()
        # vẽ robot không chọn trước (mờ hơn), robot chọn sau cùng để nằm trên
        routes.sort(key=lambda t: str(t[0].get("robot_id", "")) == self._selected_robot_id)
        for robot, items in routes:
            rid = str(robot.get("robot_id", ""))
            sel = rid == self._selected_robot_id or not self._selected_robot_id
            cur = int(robot.get("waypoint_current", 0) or 0)          # 1-based: điểm đang đi tới
            status = {}
            for i in range(len(items)):
                if cur and i < cur - 1:
                    status[i] = "done"
                elif cur and i == cur - 1:
                    status[i] = "moving"
            RS.draw_route(painter, items, to_screen, 1.0,
                          overlay=True, selected=-1, status=status,
                          color=self.route_color(rid), show_names=sel, show_dist=sel,
                          width=2.6 if sel else 1.8, scale=1.0 if sel else 0.8, dim=not sel)

    def _map_target_rect(self) -> QRectF:
        if self._map_w <= 0 or self._map_h <= 0:
            return QRectF(self.rect())
        margin = 16.0
        scale = min(max(1.0, self.width() - margin * 2) / self._map_w, max(1.0, self.height() - margin * 2) / self._map_h)
        w, h = self._map_w * scale, self._map_h * scale
        return QRectF((self.width() - w) / 2.0, (self.height() - h) / 2.0, w, h)

    def _world_to_map_screen(self, x: float, y: float, rect: QRectF, robot_id: str = "") -> QPointF:
        origin_x, origin_y, resolution, map_w, map_h, _source = self._coordinate_map_info()
        if resolution <= 0.0 or map_w <= 0 or map_h <= 0:
            return rect.center()
        map_x = (x - origin_x) / resolution
        map_y = (y - origin_y) / resolution
        pixel_x = map_x
        pixel_y = map_h - map_y
        return QPointF(rect.left() + pixel_x / map_w * rect.width(), rect.top() + pixel_y / map_h * rect.height())

    def _make_auto_fit_projector(self):
        xs = [n["x"] for n in self._graph_nodes] if self._show_graph_overlay else []
        ys = [n["y"] for n in self._graph_nodes] if self._show_graph_overlay else []
        for r in self._robots:
            xs.append(float(r.get("x", 0.0)))
            ys.append(float(r.get("y", 0.0)))
        if self._route_overlay:
            for _r, items in self.robot_routes():
                for it in items:
                    xs.append(it["x"]); ys.append(it["y"])
        if not xs:
            return lambda x, y, _rid="": QPointF(self.width() / 2.0, self.height() / 2.0)
        min_x, max_x = min(xs) - 2.0, max(xs) + 2.0
        min_y, max_y = min(ys) - 1.8, max(ys) + 1.8
        pad_x, pad_top, pad_bot = 44.0, 38.0, 52.0
        span_x = max(1.0, max_x - min_x)
        span_y = max(1.0, max_y - min_y)
        avail_w = max(1.0, self.width() - 2 * pad_x)
        avail_h = max(1.0, self.height() - pad_top - pad_bot)

        def proj(x: float, y: float, _rid: str = "") -> QPointF:
            sx = pad_x + (x - min_x) / span_x * avail_w
            sy = self.height() - pad_bot - (y - min_y) / span_y * avail_h
            return QPointF(sx, sy)

        return proj

    def _draw_grid(self, painter: QPainter) -> None:
        painter.save()
        painter.setPen(QPen(qc("#161B22"), 1))
        for x in range(0, self.width(), 32):
            painter.drawLine(x, 0, x, self.height())
        for y in range(0, self.height(), 32):
            painter.drawLine(0, y, self.width(), y)
        painter.restore()

    def _draw_arrow(self, painter: QPainter, p1: QPointF, p2: QPointF, color: QColor, size: float = 8.0) -> None:
        ang = math.atan2(p2.y() - p1.y(), p2.x() - p1.x())
        mx = p1.x() + (p2.x() - p1.x()) * 0.55
        my = p1.y() + (p2.y() - p1.y()) * 0.55
        tip = QPointF(mx + math.cos(ang) * size, my + math.sin(ang) * size)
        left = QPointF(mx + math.cos(ang + 2.5) * size * 0.8, my + math.sin(ang + 2.5) * size * 0.8)
        right = QPointF(mx + math.cos(ang - 2.5) * size * 0.8, my + math.sin(ang - 2.5) * size * 0.8)
        painter.save()
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(color)
        painter.drawPolygon(QPolygonF([tip, left, right]))
        painter.restore()

    def _draw_factory_graph(self, painter: QPainter, to_screen) -> None:
        n_map = {n["id"]: n for n in self._graph_nodes}
        pts = {n["id"]: to_screen(n["x"], n["y"]) for n in self._graph_nodes}

        # 1. Cạnh làn ảo cố định
        for e in self._graph_edges:
            p1, p2 = pts.get(e["u"]), pts.get(e["v"])
            if p1 is None or p2 is None:
                continue
            painter.save()
            pen = QPen(qc("#F85149") if e["forbidden"] else QColor(120, 150, 185), 3.0)
            if e["forbidden"]:
                pen.setStyle(Qt.PenStyle.DashLine)
            painter.setPen(pen)
            painter.drawLine(p1, p2)
            painter.restore()

        # 2. Lộ trình cố định A -> B đang chọn xem
        if len(self._highlight_route) >= 2:
            for i in range(len(self._highlight_route) - 1):
                p1 = pts.get(self._highlight_route[i])
                p2 = pts.get(self._highlight_route[i + 1])
                if p1 is None or p2 is None:
                    continue
                painter.save()
                painter.setPen(QPen(qc("#58A6FF"), 4.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                painter.drawLine(p1, p2)
                painter.restore()
                self._draw_arrow(painter, p1, p2, qc("#79C0FF"), 9.0)

        # 3. Nút: Waypoint, Nút giao, Trạm giao hàng/Băng tải, Trạm sạc, Điểm tránh, Cửa tự động
        for n in self._graph_nodes:
            nid = n["id"]
            pos = pts[nid]
            self._node_screen_positions[nid] = pos
            kind = n["kind"]
            col = NODE_COLORS.get(kind, qc("#58A6FF"))

            painter.save()
            if nid in self._node_locks:
                painter.setPen(QPen(qc("#3FB950"), 2.0))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(pos, 12.0, 12.0)

            painter.setBrush(col)
            painter.setPen(QPen(qc("#0D1117"), 1.5))
            if kind == "intersection":
                # Hình thoi cho nút giao
                poly = QPolygonF([
                    QPointF(pos.x(), pos.y() - 9),
                    QPointF(pos.x() + 9, pos.y()),
                    QPointF(pos.x(), pos.y() + 9),
                    QPointF(pos.x() - 9, pos.y()),
                ])
                painter.drawPolygon(poly)
            elif kind in ("station", "conveyor"):
                painter.drawRoundedRect(QRectF(pos.x() - 7, pos.y() - 7, 14, 14), 3, 3)
            else:
                painter.drawEllipse(pos, 7.0, 7.0)

            # Số thứ tự bước nếu nút thuộc lộ trình A -> B
            if nid in self._highlight_route:
                idx = self._highlight_route.index(nid) + 1
                badge_pt = QPointF(pos.x(), pos.y() - 15)
                painter.setBrush(qc("#1158C7"))
                painter.setPen(QPen(qc("#FFFFFF"), 1.0))
                painter.drawEllipse(badge_pt, 8.5, 8.5)
                painter.setPen(qc("#FFFFFF"))
                painter.setFont(QFont("Sans", 8, QFont.Weight.Bold))
                painter.drawText(QRectF(badge_pt.x() - 10, badge_pt.y() - 8, 20, 16), Qt.AlignmentFlag.AlignCenter, str(idx))

            painter.restore()
        self._draw_node_labels(painter, pts)

    def _draw_node_labels(self, painter: QPainter, pts: dict) -> None:
        """5.1.2: tên có nền để đọc được trên map; chỗ chật thì bớt tên, ưu tiên điểm trên đường đang xem rồi tới trạm."""
        from agv_hmi.ui.v5 import theme as TH
        from agv_hmi.ui.v5.widgets import font
        painter.save(); painter.setFont(font(12)); fm = painter.fontMetrics()
        used = [QRectF(q.x() - 9, q.y() - 9, 18, 18) for q in pts.values()]
        used += [QRectF(pts[i].x() - 10, pts[i].y() - 25, 20, 20) for i in self._highlight_route if i in pts]
        rank = {"station": 1, "conveyor": 1, "charger": 1}
        bg = QColor(TH.c("card")); bg.setAlpha(225)
        for n in sorted(self._graph_nodes, key=lambda n: (n["id"] not in self._highlight_route, rank.get(n["kind"], 2))):
            q, w, h = pts[n["id"]], fm.horizontalAdvance(n["label"]) + 10, fm.height() + 2
            for x, y in ((q.x() - w / 2, q.y() + 11), (q.x() + 13, q.y() - h / 2), (q.x() - 13 - w, q.y() - h / 2), (q.x() - w / 2, q.y() - 13 - h)):
                r = QRectF(x, y, w, h)
                if r.left() < 2 or r.right() > self.width() - 2 or any(r.intersects(u) for u in used):
                    continue
                painter.setPen(Qt.PenStyle.NoPen); painter.setBrush(bg); painter.drawRoundedRect(r, 4, 4)
                painter.setPen(TH.c("ink")); painter.drawText(r, Qt.AlignmentFlag.AlignCenter, n["label"]); used.append(r)
                break
        painter.restore()

    def _draw_header_and_legend(self, painter: QPainter) -> None:
        painter.save()
        painter.setPen(qc("#8B949E"))
        painter.setFont(QFont("Sans", 9))
        caption = T("Thái Bình Dương AMRA") + (f" · {self._map_id}" if self._map_id else "")
        painter.save(); painter.setPen(Qt.PenStyle.NoPen); painter.setBrush(qn(13, 17, 23, 225))      # 5.1.2: nền để không lẫn vào map
        painter.drawRoundedRect(QRectF(6, 5, painter.fontMetrics().horizontalAdvance(caption) + 14, 22), 6, 6); painter.restore()
        painter.drawText(12, 20, caption)
        hint = ""                                                        # 4.26.1: nói rõ vì sao không có ảnh map
        if self.map_image_missing():
            hint = T("Máy này chưa có file map {} — nhận map qua Fleet (Chia sẻ map) hoặc thư viện map.", self._map_id)
        elif not self._map_id:
            hint = T("Chọn một map ở ô «Map» phía trên để hiện ảnh map (đang ở chế độ tất cả map).")
        if hint:
            painter.setPen(qc("#E3B341"))
            painter.drawText(12, 38, hint)

        # Chú giải: ký hiệu lộ trình (cùng bộ với Navigation/Routes) khi có robot đang chạy route;
        # chú thích đồ thị làn chỉ hiện khi thật sự có đồ thị.
        entries = []                                           # (kind, label) kind: route symbol hoặc màu hex
        if self.robot_routes():
            entries += [("sym:" + k, tr(key)) for k, key in RS.legend_items()]
        if self._graph_nodes:
            entries += [("#388BFD", T("Điểm / Nút giao")), ("#3FB950", T("Trạm giao / Băng tải")),
                        ("#D29922", T("Trạm sạc")), ("#A371F7", T("Điểm tránh / Cửa")), ("#58A6FF", T("Đường xem thử"))]
        if entries:
            painter.setFont(QFont("Sans", 8))
            fm = painter.fontMetrics()
            widths = [fm.horizontalAdvance(lbl) + 30 for _, lbl in entries]
            total = min(self.width() - 20, int(sum(widths)) + 16)
            legend_rect = QRectF(10, self.height() - 32, total, 24)
            painter.setBrush(qn(13, 17, 23, 225))
            painter.setPen(QPen(qc("#30363D"), 1))
            painter.drawRoundedRect(legend_rect, 6, 6)
            x = legend_rect.left() + 10
            y = legend_rect.center().y()
            for (kind, label), w in zip(entries, widths):
                if x + w > legend_rect.right():
                    break
                if kind.startswith("sym:"):
                    k = kind[4:]
                    RS.draw_symbol(painter, x + 5, y, k, 5.5, RS.TYPE_COLOR.get(k, RS.TYPE_COLOR[RS.WORK]), k=0.5)
                else:
                    painter.setBrush(qc(kind))
                    painter.setPen(Qt.PenStyle.NoPen)
                    painter.drawEllipse(QPointF(x + 4, y), 4.0, 4.0)
                painter.setPen(qc("#8B949E"))
                painter.drawText(QPointF(x + 14, y + 4), label)
                x += w
        painter.restore()

    def _robot_color(self, robot: dict) -> QColor:
        health = str(robot.get("fleet_health", "online"))
        error = str(robot.get("error_level", "ok"))
        if health == "offline" or str(robot.get("connection")) == "offline":
            return qc("#6E7681")
        if error == "error":
            return qc("#F85149")
        if error == "warn" or health == "stale":
            return qc("#E3B341")
        if bool(robot.get("moving")):
            return qc("#58A6FF")
        return qc("#3FB950")

    def _draw_robot(self, painter: QPainter, robot: dict, pos: QPointF) -> None:
        robot_id = str(robot.get("robot_id", "?"))
        self._robot_screen_positions[robot_id] = pos
        selected = robot_id == self._selected_robot_id
        color = self._robot_color(robot)
        yaw = float(robot.get("yaw", 0.0))

        painter.save()
        painter.translate(pos)
        painter.rotate(-math.degrees(yaw))
        painter.setBrush(color)
        painter.setPen(QPen(qc("#FFFFFF"), 2.2 if selected else 1.4))
        painter.drawRoundedRect(QRectF(-16, -10, 32, 20), 5, 5)
        painter.setBrush(qc("#010409"))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawPolygon(QPolygonF([QPointF(13, 0), QPointF(6, -5), QPointF(6, 5)]))
        painter.restore()

        painter.save()
        has_route = bool(robot.get("route_path")) and self._route_overlay
        painter.setPen(self.route_color(robot_id) if has_route else qc("#E6EDF3"))
        painter.setFont(QFont("Sans", 9, QFont.Weight.Bold))
        painter.drawText(QPointF(pos.x() + 18, pos.y() - 10), robot_id)
        painter.restore()

    def mousePressEvent(self, event) -> None:
        if event.button() != Qt.MouseButton.LeftButton:
            return
        point = event.position()
        nearest_id, nearest_dist = "", 24.0
        for robot_id, rpt in self._robot_screen_positions.items():
            d = math.hypot(point.x() - rpt.x(), point.y() - rpt.y())
            if d < nearest_dist:
                nearest_id, nearest_dist = robot_id, d
        if nearest_id:
            self.robot_selected.emit(nearest_id)
            return
        nearest_nid, n_dist = "", 18.0
        for nid, npt in self._node_screen_positions.items():
            d = math.hypot(point.x() - npt.x(), point.y() - npt.y())
            if d < n_dist:
                nearest_nid, n_dist = nid, d
        if nearest_nid:
            self.node_selected.emit(nearest_nid)
